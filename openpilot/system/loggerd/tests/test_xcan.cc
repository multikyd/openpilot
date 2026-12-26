// Offline only: exercise the disk format with local socket pairs, never a CAN transmitter.
#include <cassert>
#include <cstdio>
#include "system/loggerd/xcan.h"
#include "system/loggerd/zstd_writer.h"

struct TestLog {
  ZstdFileWriter rlog{"/dev/null", 1};
  int frames = 0;
  void write(kj::ArrayPtr<kj::byte> bytes, bool in_qlog) {
    assert(!in_qlog);
    capnp::FlatArrayMessageReader reader(kj::arrayPtr(reinterpret_cast<const capnp::word *>(bytes.begin()), bytes.size() / 8));
    auto event = reader.getRoot<cereal::Event>();
    assert(event.isCan() && event.getValid() && event.getLogMonoTime() > 0);
    for (auto frame : event.getCan()) {
      if (frame.getSrc() == 4) {
        assert(frame.getAddress() == 0x123 && frame.getDat().size() == 8);
      } else {
        assert(frame.getSrc() == 5 && frame.getAddress() == 0x1abcde);
        assert(frame.getDat().size() == 64 && frame.getDat()[63] == 0xab);
      }
      ++frames;
    }
    rlog.write(bytes);
  }
};

static void test_mode() {
  struct Reply {
    nlmsghdr header;
    ifinfomsg link;
    rtattr info, data, mode;
    can_ctrlmode ctrl;
  } r = {};
  r.header.nlmsg_len = sizeof(r);
  r.header.nlmsg_type = RTM_NEWLINK;
  r.link.ifi_index = 10;
  r.link.ifi_flags = IFF_UP;
  r.info = {RTA_LENGTH(2 * sizeof(rtattr) + sizeof(r.ctrl)), IFLA_LINKINFO};
  r.data = {RTA_LENGTH(sizeof(rtattr) + sizeof(r.ctrl)), IFLA_INFO_DATA};
  r.mode = {RTA_LENGTH(sizeof(r.ctrl)), IFLA_CAN_CTRLMODE};
  auto passive = [&]() { return xcan::passive_reply(reinterpret_cast<char *>(&r), sizeof(r), 10); };
  assert(!passive());
  r.ctrl.flags = CAN_CTRLMODE_FD;
  assert(!passive());
  r.ctrl.flags |= CAN_CTRLMODE_LISTENONLY;
  assert(passive());
  r.link.ifi_flags = 0;
  assert(!passive());
  r.link.ifi_flags = IFF_UP;
  r.link.ifi_index = 11;
  assert(!passive());
}

int main() {
  test_mode();
  TestLog log;
  xcan::Channel inputs[2];
  auto drain = [&]() { xcan::Recorder::record(log, inputs, nanos_since_boot()); };
  drain();
  assert(log.frames == 0);
  int peers[2];
  for (int i = 0; i < 2; ++i) {
    int pair[2];
    assert(socketpair(AF_UNIX, SOCK_SEQPACKET, 0, pair) == 0);
    inputs[i].fd = pair[0];
    peers[i] = pair[1];
    int on = 1;
    assert(setsockopt(pair[0], SOL_SOCKET, SO_TIMESTAMPNS, &on, sizeof(on)) == 0);
  }
  canfd_frame frame = {};
  frame.can_id = 0x123;
  frame.len = 8;
  assert(write(peers[0], &frame, CAN_MTU) == CAN_MTU);
  frame.len = 9;
  assert(write(peers[0], &frame, CAN_MTU) == CAN_MTU);
  frame.can_id = CAN_RTR_FLAG;
  frame.len = 0;
  assert(write(peers[0], &frame, CAN_MTU) == CAN_MTU);
  frame.can_id = CAN_ERR_FLAG;
  assert(write(peers[0], &frame, CAN_MTU) == CAN_MTU);
  frame.can_id = CAN_EFF_FLAG | 0x1abcde;
  frame.len = 64;
  frame.data[63] = 0xab;
  assert(write(peers[1], &frame, CANFD_MTU) == CANFD_MTU);
  drain();
  assert(log.frames == 2);
  close(peers[0]);
  assert(write(peers[1], &frame, CANFD_MTU) == CANFD_MTU);
  drain();
  assert(inputs[0].fd == -1 && log.frames == 3);
  close(peers[1]);
  drain();
  assert(inputs[1].fd == -1 && log.frames == 3);
  puts("PASS: no input, classic, FD, invalid length, RTR/error, disconnect and remaining channel");
}
