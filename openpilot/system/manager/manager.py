#!/usr/bin/env python3
import datetime
import os
import signal
import sys
import time
import traceback
import subprocess

from openpilot.cereal import log
import openpilot.cereal.messaging as messaging
from openpilot.common.utils import atomic_write
from openpilot.common.params import Params, ParamKeyFlag
from openpilot.common.text_window import TextWindow
from openpilot.common.hardware import HARDWARE
from openpilot.system.manager.helpers import unblock_stdout, save_bootlog
from openpilot.system.manager.process import ensure_running
from openpilot.system.manager.process_config import managed_processes
from openpilot.system.athena.registration import register, UNREGISTERED_DONGLE_ID
from openpilot.common.swaglog import cloudlog, add_file_handler
from openpilot.common.version import get_build_metadata
from openpilot.common.hardware.hw import Paths
from openpilot.selfdrive.kisapilot.crash_diagnostics import read_fatal_stack

import importlib.util


# KYD: Reap a crashed navigation process after a delay so the normal manager can restart it.
class KisaNavigationRecovery:
  RETRY_SECONDS = 5.

  def __init__(self):
    self.failed_process = None
    self.retry_at = 0.

  def update(self, process, wanted, now):
    child = process.proc
    if not wanted or process.shutting_down or child is None or child.exitcode is None:
      self.failed_process = None
      return

    if child is not self.failed_process:
      self.failed_process = child
      self.retry_at = now + self.RETRY_SECONDS
    elif now >= self.retry_at:
      process.stop()
      self.failed_process = None
      cloudlog.event('kisa_navigation_restart_requested', pid=child.pid, exit_code=child.exitcode)


# KYD: Wait for the companion dependency while allowing the other processes to start.
class KisaAgentFlaskSetup:
  RETRY_SECONDS = 30
  INSTALL_TIMEOUT_SECONDS = 60
  COMMAND = [sys.executable, "-m", "openpilot.selfdrive.kisapilot.agent_flask"]

  def __init__(self):
    self.installer: subprocess.Popen | None = None
    self.next_action_at = 0.0
    self.ready = False

  def update(self) -> bool:
    if self.ready:
      return True

    now = time.monotonic()
    install_finished = self.installer is not None
    if self.installer is not None:
      if self.installer.poll() is None and now < self.next_action_at:
        return False
      self.close()
    elif now < self.next_action_at:
      return False

    try:
      verify = subprocess.run([*self.COMMAND, "check"], stderr=subprocess.DEVNULL, timeout=3)
      self.ready = verify.returncode == 0
    except (OSError, subprocess.SubprocessError):
      pass
    if self.ready:
      return True

    if install_finished:
      cloudlog.warning(f"KisaAgent Flask unavailable after install attempt; retrying in {self.RETRY_SECONDS}s")
      self.next_action_at = now + self.RETRY_SECONDS
      return False

    try:
      self.installer = subprocess.Popen([*self.COMMAND, "install"])
      self.next_action_at = now + self.INSTALL_TIMEOUT_SECONDS
    except OSError as e:
      cloudlog.warning(f"KisaAgent Flask installer did not start: {e}")
      self.next_action_at = now + self.RETRY_SECONDS
    return False

  def close(self) -> None:
    if self.installer is not None:
      if self.installer.poll() is None:
        self.installer.kill()
      self.installer.wait()
      self.installer = None


def migrate_bump_learning_limit(params: Params) -> None:
  # Apply the new limit once, before any navigation or settings process starts.
  if not params.get_bool("BumpLearningIncrease15Applied"):
    params.put("BumpLearningMaxIncreaseKph", 15, block=True)
    params.put_bool("BumpLearningIncrease15Applied", True, block=True)


def manager_init() -> None:
  # KYD: Keep the current startup policy with boot logging disabled.
  #save_bootlog()

  build_metadata = get_build_metadata()

  params = Params()
  params.clear_all(ParamKeyFlag.CLEAR_ON_MANAGER_START)
  params.clear_all(ParamKeyFlag.CLEAR_ON_ONROAD_TRANSITION)
  params.clear_all(ParamKeyFlag.CLEAR_ON_OFFROAD_TRANSITION)
  params.clear_all(ParamKeyFlag.CLEAR_ON_IGNITION_ON)
  if build_metadata.release_channel:
    params.clear_all(ParamKeyFlag.DEVELOPMENT_ONLY)

  if params.get_bool("RecordFrontLock"):
    params.put_bool("RecordFront", True, block=True)

  migrate_bump_learning_limit(params)

  # set unset params to their default value
  for k in params.all_keys():
    default_value = params.get_default_value(k)
    if default_value is not None and params.get(k) is None:
      params.put(k, default_value, block=True)

  # Create folders needed for msgq
  try:
    os.mkdir(Paths.shm_path())
  except FileExistsError:
    pass
  except PermissionError:
    print(f"WARNING: failed to make {Paths.shm_path()}")

  # set params
  serial = HARDWARE.get_serial()
  params.put("Version", build_metadata.openpilot.version, block=True)
  params.put("GitCommit", build_metadata.openpilot.git_commit, block=True)
  params.put("GitCommitDate", build_metadata.openpilot.git_commit_date, block=True)
  params.put("GitBranch", build_metadata.channel, block=True)
  params.put("GitRemote", build_metadata.openpilot.git_origin, block=True)
  params.put_bool("IsTestedBranch", build_metadata.tested_channel, block=True)
  params.put_bool("IsReleaseBranch", build_metadata.release_channel, block=True)
  params.put("HardwareSerial", serial, block=True)

  # set dongle id
  reg_res = register(show_spinner=True)
  if reg_res:
    dongle_id = reg_res
  else:
    raise Exception(f"Registration failed for device {serial}")
  os.environ['DONGLE_ID'] = dongle_id  # Needed for swaglog
  os.environ['GIT_ORIGIN'] = build_metadata.openpilot.git_normalized_origin # Needed for swaglog
  os.environ['GIT_BRANCH'] = build_metadata.channel # Needed for swaglog
  os.environ['GIT_COMMIT'] = build_metadata.openpilot.git_commit # Needed for swaglog

  if not build_metadata.openpilot.is_dirty:
    os.environ['CLEAN'] = '1'

  # init logging
  cloudlog.bind_global(dongle_id=dongle_id,
                       version=build_metadata.openpilot.version,
                       origin=build_metadata.openpilot.git_normalized_origin,
                       branch=build_metadata.channel,
                       commit=build_metadata.openpilot.git_commit,
                       dirty=build_metadata.openpilot.is_dirty,
                       device=HARDWARE.get_device_type())

  # Merge before navigation reads its in-memory copy. A failed optional
  # import must not prevent startup or leak private route data into logs.
  try:
    from openpilot.selfdrive.kisapilot.bump_replay_import import import_once
    skipped = import_once(params, dongle_id, serial)
    if skipped is not None:
      cloudlog.event('bump_replay_imported', skipped_full=skipped)
  except Exception as exc:
    cloudlog.warning(f"Bump replay import deferred ({type(exc).__name__})")

  # kisapilot
  if os.path.isfile('/data/log/error.txt'):
    os.remove('/data/log/error.txt')

  if importlib.util.find_spec("shapely") is None:
    print("shapely Installing...")
    os.system("pip install shapely")
    print("shapely Installed!")
  if importlib.util.find_spec("netifaces") is None:
    print("netifaces Installing...")
    os.system("pip install netifaces")
    print("netifaces Installed!")


def manager_cleanup() -> None:
  # send signals to kill all procs
  for p in managed_processes.values():
    p.stop(block=False)

  # ensure all are killed
  for p in managed_processes.values():
    p.stop(block=True)

  cloudlog.info("everything is dead")


def manager_thread(kisa_flask: KisaAgentFlaskSetup) -> bool:
  cloudlog.bind(daemon="manager")
  cloudlog.info("manager start")
  cloudlog.info({"environ": os.environ})

  params = Params()

  ignore: list[str] = []
  if params.get("DongleId") in (None, UNREGISTERED_DONGLE_ID):
    ignore += ["manage_athenad", "uploader"]
  if os.getenv("NOBOARD") is not None:
    ignore.append("pandad")
  ignore += [x for x in os.getenv("BLOCK", "").split(",") if len(x) > 0]
  needs_kisa_flask = managed_processes["kisa_agent"].enabled and "kisa_agent" not in ignore
  waiting_for_flask = [*ignore, "kisa_agent"]

  sm = messaging.SubMaster(['deviceState', 'carParams', 'pandaStates'], poll='deviceState')
  pm = messaging.PubMaster(['managerState'])

  params.put_bool("IsOffroad", True, block=True)
  not_run = waiting_for_flask if needs_kisa_flask and not kisa_flask.update() else ignore
  ensure_running(managed_processes.values(), False, params=params, CP=sm['carParams'], not_run=not_run)

  started_prev = False
  ignition_prev = False
  reported_kisa_exits = {}
  kisa_navigation_recovery = KisaNavigationRecovery()
  boot_key = os.environ.pop("KYD_BOOT_KEY", "")

  while True:
    sm.update(1000)

    started = sm['deviceState'].started

    if started and not started_prev:
      params.clear_all(ParamKeyFlag.CLEAR_ON_ONROAD_TRANSITION)
      reported_kisa_exits.clear()
    elif not started and started_prev:
      params.clear_all(ParamKeyFlag.CLEAR_ON_OFFROAD_TRANSITION)

    ignition = any(ps.ignitionLine or ps.ignitionCan for ps in sm['pandaStates'] if ps.pandaType != log.PandaState.PandaType.unknown)
    if ignition and not ignition_prev:
      params.clear_all(ParamKeyFlag.CLEAR_ON_IGNITION_ON)

    # update offroad state for services that don't subscribe to deviceState
    if started != started_prev:
      params.put_bool("IsOffroad", not started, block=True)

    started_prev = started
    ignition_prev = ignition

    from openpilot.selfdrive.kisapilot.auto_crash_capture import capture_service
    # KYD: Pass the onroad state to the local crash recorder.
    capture_service().set_onroad(started or not sm.all_checks(['deviceState']))
    not_run = waiting_for_flask if needs_kisa_flask and not kisa_flask.update() else ignore
    ensure_running(managed_processes.values(), started, params=params, CP=sm['carParams'], not_run=not_run)

    running = ' '.join("{}{}\u001b[0m".format("\u001b[32m" if p.proc.is_alive() else "\u001b[31m", p.name)
                       for p in managed_processes.values() if p.proc)
    print(running)
    cloudlog.debug(running)

    # send managerState
    msg = messaging.new_message('managerState', valid=True)
    processes = [p.get_process_state_msg() for p in managed_processes.values()]
    msg.managerState.processes = processes
    pm.send('managerState', msg)

    # KYD: a failed startup must leave the next boot on the normal build path.
    if boot_key:
      from openpilot.system.manager.kyd_prebuilt import confirm_on_startup
      boot_key = confirm_on_startup(boot_key, sm.all_checks(['deviceState']), processes)

    # KYD: Record each crash once in the current drive, including the local fatal stack.
    if started:
      for process in processes:
        if (process.name in ('kisa_agent', 'kisa_navigation') and process.shouldBeRunning and
            not process.running and process.exitCode != 0 and reported_kisa_exits.get(process.name) != process.pid):
          cloudlog.event('kisa_process_exit', name=process.name, pid=process.pid, exit_code=process.exitCode,
                         fatal_stack=read_fatal_stack(process.pid) if process.exitCode < 0 else '', error=True)
          reported_kisa_exits[process.name] = process.pid

    navigation = managed_processes['kisa_navigation']
    kisa_navigation_recovery.update(navigation, navigation.enabled and navigation.name not in not_run,
                                    time.monotonic())

    # kick AGNOS power monitoring watchdog
    try:
      if sm.all_checks(['deviceState']):
        with atomic_write("/var/tmp/power_watchdog", "w", overwrite=True) as f:
          f.write(str(time.monotonic()))
    except Exception:
      pass

    # Exit main loop when uninstall/shutdown/reboot is needed
    for param in ("DoUninstall", "DoShutdown", "DoReboot"):
      if params.get_bool(param):
        if param == "DoReboot" and HARDWARE.get_device_type() == "mici":
          from openpilot.selfdrive.kisapilot.reboot_guard import verify_manager_reboot
          try:
            verified = verify_manager_reboot(params, managed_processes["pandad"])
          except Exception:
            cloudlog.exception("Panda handoff check failed")
            verified = False
          if not verified:
            params.put_bool("DoReboot", False, block=True)
            cloudlog.error("Reboot cancelled: controls, relay or CAN feedback not confirmed")
            continue
        params.put("LastManagerExitReason", f"{param} {datetime.datetime.now()}", block=True)
        cloudlog.warning(f"Shutting down manager - {param} set")
        return param == "DoReboot"


def main() -> None:
  try:
    subprocess.run(
      ["pkill", "-f", "kisa_agent.py"],
      stdout=subprocess.DEVNULL,
      stderr=subprocess.DEVNULL
    )
  except Exception as e:
    print("Failed to stop kisa_agent:", e)

  manager_init()
  if os.getenv("PREPAREONLY") is not None:
    return

  # SystemExit on sigterm
  signal.signal(signal.SIGTERM, lambda signum, frame: sys.exit(1))

  kisa_flask = KisaAgentFlaskSetup()
  reboot_approved = False
  try:
    reboot_approved = manager_thread(kisa_flask)
  except Exception:
    traceback.print_exc()
    cloudlog.exception("crash")
  finally:
    kisa_flask.close()
    from openpilot.selfdrive.kisapilot.auto_crash_capture import capture_service
    capture_service().close()
    manager_cleanup()

  params = Params()
  if params.get_bool("DoUninstall"):
    cloudlog.warning("uninstalling")
    HARDWARE.uninstall()
  elif reboot_approved and params.get_bool("DoReboot"):
    cloudlog.warning("reboot")
    HARDWARE.reboot()
  elif params.get_bool("DoShutdown"):
    cloudlog.warning("shutdown")
    HARDWARE.shutdown()


if __name__ == "__main__":
  unblock_stdout()

  try:
    main()
  except KeyboardInterrupt:
    print("got CTRL-C, exiting")
  except Exception:
    add_file_handler(cloudlog)
    cloudlog.exception("Manager failed to start")

    try:
      managed_processes['ui'].stop()
    except Exception:
      pass

    # Show last 3 lines of traceback
    error = traceback.format_exc(-3)
    error = "Manager failed to start\n\n" + error
    with TextWindow(error) as t:
      t.wait_for_exit()

    raise

  # manual exit because we are forked
  sys.exit(0)
