#pragma once

#ifdef __linux__
#include <net/if.h>
#include <linux/can.h>
#include <linux/can/netlink.h>
#include <linux/can/raw.h>
#include <linux/rtnetlink.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <fstream>
#include <string>

#include "common/timing.h"
#include "openpilot/cereal/messaging/messaging.h"

namespace xcan {

inline rtattr *attribute(void *data, int len, int type) {
  for (auto *a = static_cast<rtattr *>(data); RTA_OK(a, len); a = RTA_NEXT(a, len)) {
    if ((a->rta_type & NLA_TYPE_MASK) == type) return a;
  }
  return nullptr;
}

inline bool passive_reply(char *buf, ssize_t size, int index) {
  auto *h = reinterpret_cast<nlmsghdr *>(buf);
  if (size < static_cast<ssize_t>(NLMSG_LENGTH(sizeof(ifinfomsg))) || !NLMSG_OK(h, size) ||
      h->nlmsg_type != RTM_NEWLINK || h->nlmsg_len < NLMSG_LENGTH(sizeof(ifinfomsg))) return false;
  auto *link = static_cast<ifinfomsg *>(NLMSG_DATA(h));
  if (link->ifi_index != index || !(link->ifi_flags & IFF_UP)) return false;
  auto *info = attribute(IFLA_RTA(link), IFLA_PAYLOAD(h), IFLA_LINKINFO);
  if (!info) return false;
  auto *data = attribute(RTA_DATA(info), RTA_PAYLOAD(info), IFLA_INFO_DATA);
  if (!data) return false;
  auto *mode = attribute(RTA_DATA(data), RTA_PAYLOAD(data), IFLA_CAN_CTRLMODE);
  if (!mode || RTA_PAYLOAD(mode) < sizeof(can_ctrlmode)) return false;
  return (static_cast<can_ctrlmode *>(RTA_DATA(mode))->flags & CAN_CTRLMODE_LISTENONLY) != 0;
}

// Query link state only. Never configure, enable or transmit on a vehicle bus.
inline bool passive(int index) {
  struct Request {
    nlmsghdr header;
    ifinfomsg link;
  } req = {};
  req.header.nlmsg_len = sizeof(req);
  req.header.nlmsg_type = RTM_GETLINK;
  req.header.nlmsg_flags = NLM_F_REQUEST;
  req.link.ifi_index = index;
  int fd = socket(AF_NETLINK, SOCK_RAW | SOCK_CLOEXEC | SOCK_NONBLOCK, NETLINK_ROUTE);
  if (fd < 0) return false;
  alignas(nlmsghdr) char buf[8192];
  sockaddr_nl kernel = {};
  kernel.nl_family = AF_NETLINK;
  ssize_t size = -1;
  if (sendto(fd, &req, sizeof(req), 0, reinterpret_cast<sockaddr *>(&kernel), sizeof(kernel)) == sizeof(req)) {
    size = recv(fd, buf, sizeof(buf), 0);
  }
  close(fd);
  return passive_reply(buf, size, index);
}

inline int channel_index(int channel) {
  const char *name = channel == 0 ? "can0" : "can1";
  std::string base = std::string("/sys/class/net/") + name;
  std::ifstream device(base + "/device/uevent");
  if (!device) return 0;
  std::string line;
  bool peak = false, xcan = false;
  while (std::getline(device, line)) {
    peak |= line == "DRIVER=peak_usb";
    xcan |= line.rfind("PRODUCT=c72/11/", 0) == 0;
  }
  int id = -1;
  std::ifstream(base + "/dev_id") >> std::hex >> id;
  if (!peak || !xcan || id != channel) return 0;
  unsigned flags = 0;
  std::ifstream(base + "/flags") >> std::hex >> flags;
  if (!(flags & IFF_UP)) return 0;
  int index = if_nametoindex(name);
  return index && passive(index) ? index : 0;
}

struct Frame {
  uint64_t time;
  uint8_t src;
  canfd_frame raw;
};

inline bool valid(const canfd_frame &raw, ssize_t size) {
  if (raw.can_id & (CAN_RTR_FLAG | CAN_ERR_FLAG)) return false;
  return (size == CAN_MTU && raw.len <= CAN_MAX_DLEN) || (size == CANFD_MTU && raw.len <= CANFD_MAX_DLEN);
}

struct Channel {
  int fd = -1;
  int index = 0;

  Channel() = default;
  Channel(const Channel &) = delete;
  Channel &operator=(const Channel &) = delete;
  ~Channel() { reset(); }
  void reset() {
    if (fd >= 0) close(fd);
    fd = -1;
    index = 0;
  }

  void refresh(int next) {
    if (next == index) return;
    reset();
    if (!next) return;
    fd = socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW);
    if (fd < 0) return;
    sockaddr_can addr = {};
    addr.can_family = AF_CAN;
    addr.can_ifindex = next;
    int on = 1;
    if (setsockopt(fd, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &on, sizeof(on)) ||
        setsockopt(fd, SOL_SOCKET, SO_TIMESTAMPNS, &on, sizeof(on)) ||
        bind(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr))) {
      reset();
      return;
    }
    index = next;
  }

  // Bound work per channel so a noisy or disconnected adapter cannot stall loggerd.
  int drain(Frame *out, uint8_t src, uint64_t boot, uint64_t epoch) {
    int count = 0;
    for (int i = 0; fd >= 0 && i < 128; ++i) {
      Frame &frame = out[count];
      alignas(cmsghdr) char control[CMSG_SPACE(sizeof(timespec))];
      iovec vec = {&frame.raw, sizeof(frame.raw)};
      msghdr msg = {};
      msg.msg_iov = &vec;
      msg.msg_iovlen = 1;
      msg.msg_control = control;
      msg.msg_controllen = sizeof(control);
      ssize_t size = recvmsg(fd, &msg, MSG_DONTWAIT);
      if (size < 0) {
        if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) reset();
        break;
      }
      if (!size) { reset(); break; }
      if ((msg.msg_flags & (MSG_TRUNC | MSG_DONTROUTE)) || !valid(frame.raw, size)) continue;
      frame.src = src;
      frame.time = boot;
      // Socket timestamps use realtime. Discard invalid offsets across wall clock adjustments.
      for (auto *c = CMSG_FIRSTHDR(&msg); c; c = CMSG_NXTHDR(&msg, c)) {
        if (c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_TIMESTAMPNS && c->cmsg_len >= CMSG_LEN(sizeof(timespec))) {
          timespec ts;
          memcpy(&ts, CMSG_DATA(c), sizeof(ts));
          uint64_t age = epoch - (ts.tv_sec * 1000000000ULL + ts.tv_nsec);
          if (age < 1000000000ULL && age < boot) frame.time -= age;
        }
      }
      ++count;
    }
    return count;
  }
};

class Recorder {
public:
  template <typename Logger>
  void poll(Logger &logger) {
    uint64_t now = nanos_since_boot();
    if (now >= next_check) {
      next_check = now + 2000000000ULL;
      for (int i = 0; i < 2; ++i) channels[i].refresh(channel_index(i));
    }
    if (channels[0].fd < 0 && channels[1].fd < 0) return;
    if (now < next_read) return;
    next_read = now + 2000000ULL;
    record(logger, channels, now);
  }

  template <typename Logger>
  static void record(Logger &logger, Channel (&inputs)[2], uint64_t now) {
    Frame frames[256];
    uint64_t epoch = nanos_since_epoch();
    int n = inputs[0].drain(frames, 4, now, epoch);
    n += inputs[1].drain(frames + n, 5, now, epoch);
    if (!n) return;
    std::stable_sort(frames, frames + n, [](const Frame &a, const Frame &b) { return a.time < b.time; });
    for (int i = 0; i < n;) {
      int end = i + 1;
      while (end < n && frames[end].time - frames[i].time < 1000000ULL) ++end;
      MessageBuilder message;
      auto event = message.initEvent();
      event.setLogMonoTime(frames[i].time);
      auto can = event.initCan(end - i);
      for (int j = i; j < end; ++j) {
        auto &raw = frames[j].raw;
        can[j - i].setAddress(raw.can_id & (raw.can_id & CAN_EFF_FLAG ? CAN_EFF_MASK : CAN_SFF_MASK));
        can[j - i].setSrc(frames[j].src);
        can[j - i].setDat(kj::arrayPtr(raw.data, raw.len));
      }
      // A regular CAN event on disk only. No publication to can/sendcan or qlog.
      logger.write(message.toBytes(), false);
      i = end;
    }
  }

private:
  Channel channels[2];
  uint64_t next_check = 0, next_read = 0;
};

}  // namespace xcan
#endif
