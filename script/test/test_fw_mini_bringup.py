#!/usr/bin/env python3
"""Offline startup failure/ownership tests. No ROS, CAN, sudo or motion."""
import contextlib
import io
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import fw_mini_bringup as b


class FakeManager:
    def __init__(self):
        self.session = Path("/tmp/not-created-by-test")
        self.started, self.reused, self.events = [], [], []

    def start(self, name, command):
        self.started.append(name)
        self.events.append((name, command))

    def say(self, line):
        pass

    def reuse(self, name):
        self.reused.append(name)

    def wait(self, label, predicate, timeout):
        if not predicate():
            raise b.BringupError("not ready: " + label)


class FakeHealth:
    def __init__(self, manager):
        self.manager = manager
        self.available_scan = True
        self.available_feedback = True
        self.other_controller = False
        self.statics = set()
        self.master = SimpleNamespace(getSystemState=lambda: [[], [], [["/fw_mini_bridge/enable", ["/fw_mini_bridge"]]]])

    def node(self, name):
        if name == "/fw_mini_bridge":
            return self.other_controller or "hardware" in self.manager.started
        return name == "/neupan_node" and "hardware" in self.manager.started

    def publishers(self, topic):
        return ["/fw_mini_bridge"] if topic == "/ctrl_cmd" and "hardware" in self.manager.started else []

    def param(self, name, default=None):
        return False if name == "/fw_mini_fusion/stationary_view" else default

    def fresh(self, topic, **kwargs):
        if topic == "/scan":
            return self.available_scan
        if topic in ("/ctrl_fb", "/io_fb"):
            return self.available_feedback
        # A real planner does not emit diagnostics until a goal is supplied.
        return topic != "/neupan_diagnostics"

    def pose_fresh(self, *args):
        return True

    def transform(self, *args):
        return None

    def existing_static(self, *edge):
        return edge in self.statics or "static_tf" in self.manager.started

    def sample(self, topic):
        return SimpleNamespace(status=[SimpleNamespace(level=0)], data=False, ctrl_fb_gear=6, io_fb_joypad_ctrl=True, io_fb_estop=False), 1.0, 2


class BringupTests(unittest.TestCase):
    def opts(self, *args):
        return b.arguments(["--no-rviz"] + list(args))

    def test_perception_fusion_routes_scan_and_view_without_motor_nodes(self):
        text = io.StringIO()
        with contextlib.redirect_stdout(text):
            self.assertEqual(b.main(["--dry-run", "--perception-only", "--fusion", "--rviz"]), 0)
        for value in ("fw_mini_fusion.launch", "fw_mini_fusion.rviz",
                      "fw_mini_confirmation.launch", "fixed_frame:=map", "/neupan/pending_obstacles",
                      "cloud_topic:=/neupan/fused_cloud", "/neupan/fusion_diagnostics"):
            self.assertIn(value, text.getvalue())
        self.assertNotIn("fw_mini_driver.launch", text.getvalue())
        self.assertNotIn("fw_mini_hardware.launch", text.getvalue())

    def test_navigation_uses_its_own_confirmation_only(self):
        text = io.StringIO()
        with contextlib.redirect_stdout(text):
            self.assertEqual(b.main(["--dry-run", "--fusion", "--no-rviz"]), 0)
        self.assertIn("fw_mini_hardware.launch", text.getvalue())
        self.assertNotIn("fw_mini_confirmation.launch", text.getvalue())
        manager = FakeManager()
        health = FakeHealth(manager)
        health.node = lambda name: name == "/neupan_confirmation"
        with self.assertRaisesRegex(b.BringupError, "已有障碍点确认发布者"):
            b.bringup(self.opts(), manager, health, "can0")
        self.assertFalse(manager.started)

    def test_default_refuses_missing_probe_or_tf_before_hardware(self):
        for level in (None, 1):
            manager = FakeManager()
            health = FakeHealth(manager)
            health.sample = lambda topic: (None if level is None else
                SimpleNamespace(status=[SimpleNamespace(level=level)]), 0, 0)
            with self.assertRaisesRegex(b.BringupError, "双超声波"):
                b.bringup(self.opts(), manager, health, "can0")
            self.assertIn("fusion", manager.started)
            self.assertNotIn("driver", manager.started)

    def test_without_fusion_retains_standalone_lidar(self):
        text = io.StringIO()
        with contextlib.redirect_stdout(text):
            self.assertEqual(b.main(["--dry-run", "--perception-only", "--lidar-only"]), 0)
        self.assertNotIn("fw_mini_fusion.launch", text.getvalue())
        self.assertIn("cloud_topic:=/neupan/obstacle_cloud", text.getvalue())

    def test_preview_never_sources_or_runs_or_creates_logs(self):
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp) / "must_not_exist"
            with patch.object(b, "load_environment", side_effect=AssertionError("source")), \
                    patch.object(b.subprocess, "run", side_effect=AssertionError("execute")), \
                    contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(b.main(["--dry-run", "--log-root", str(output)]), 0)
            self.assertFalse(output.exists())

    def test_can_selection_uses_driver_not_number(self):
        with tempfile.TemporaryDirectory() as tmp:
            net = Path(tmp)
            for name, driver in (("can0", "slcan"), ("can1", "slcan"), ("can2", "peak_usb")):
                path = net / name
                (path / "device").mkdir(parents=True)
                (path / "type").write_text("280\n")
                (path / "device/driver").symlink_to(net / "drivers" / driver)
            self.assertEqual(b.peak_interface("auto", net), "can2")
            with self.assertRaises(b.BringupError):
                b.peak_interface("can0", net)
            (net / "can0/device/driver").unlink()
            (net / "can0/device/driver").symlink_to(net / "drivers/peak_usb")
            with self.assertRaises(b.BringupError):
                b.peak_interface("auto", net)
            self.assertEqual(b.peak_interface("can0", net), "can0")

    def test_mount_tf_is_loaded_exactly_without_forcing_inverse_translations(self):
        transforms = b.load_installation_transforms(self.opts().package_root)
        self.assertEqual(set(transforms),set(b.FRAME_EDGES))
        with tempfile.TemporaryDirectory() as tmp:
            launch=Path(tmp)/'launch/fw_mini_tf.launch';launch.parent.mkdir()
            launch.write_text('<launch><node type="static_transform_publisher" '
                'args="0.2 -0.03 -0.4 0 0 0 1 body base_link"/>'
                '<node type="static_transform_publisher" '
                'args="0.25 0.02 0.375 0 0 0 1 map camera_init"/></launch>')
            actual=b.load_installation_transforms(Path(tmp))
            self.assertEqual(actual['body','base_link'][0],(.2,-.03,-.4))
            self.assertEqual(actual['map','camera_init'][0],(.25,.02,.375))

    def test_invalid_calibration_is_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            launch=Path(tmp)/'launch/fw_mini_tf.launch'
            launch.parent.mkdir()
            for values in ['0 0 0 0 0 0 0', 'nan 0 0 0 0 0 1']:
                launch.write_text('<launch><node type="static_transform_publisher" args="'+values+' body base_link"/></launch>')
                with self.assertRaises(b.BringupError):b.load_installation_transforms(Path(tmp))

    def test_can_is_not_reset_under_existing_driver_or_when_healthy(self):
        healthy = dict(up=True, bitrate=500000, state="ERROR-ACTIVE")
        with patch.object(b, "can_state", return_value=healthy), patch.object(b.subprocess, "run") as run:
            b.configure_can("can0", True, lambda _: None)
            run.assert_not_called()
        with patch.object(b, "can_state", return_value=dict(up=False, bitrate=250000, state="STOPPED")), \
                patch.object(b.subprocess, "run") as run:
            with self.assertRaises(b.BringupError):
                b.configure_can("can0", True, lambda _: None)
            run.assert_not_called()

    def test_no_bridge_is_started_until_scan_and_feedback_ready(self):
        for failure in ("available_scan", "available_feedback"):
            manager = FakeManager()
            health = FakeHealth(manager)
            setattr(health, failure, False)
            with patch.object(b, "configure_can"):
                with self.assertRaises(b.BringupError):
                    b.bringup(self.opts(), manager, health, "can0")
            self.assertNotIn("hardware", manager.started)

    def test_existing_controller_is_not_replaced(self):
        manager = FakeManager()
        health = FakeHealth(manager)
        health.other_controller = True
        with self.assertRaises(b.BringupError):
            b.bringup(self.opts(), manager, health, "can0")
        self.assertEqual(manager.started, [])

    def test_reused_filter_must_match_current_perception_config(self):
        manager = FakeManager()
        health = FakeHealth(manager)
        real_node = health.node
        health.node = lambda name: name == "/neupan_livox_filter" or real_node(name)
        with patch.object(b, "configure_can") as configure:
            with self.assertRaisesRegex(b.BringupError, "已运行近距过滤"):
                b.bringup(self.opts(), manager, health, "can0")
            configure.assert_not_called()
        self.assertIn("cloud_filter", manager.reused)
        self.assertNotIn("driver", manager.started)

    def test_full_start_requires_no_goal_and_never_calls_enable(self):
        manager = FakeManager()
        health = FakeHealth(manager)
        with patch.object(b, "configure_can"):
            b.bringup(self.opts(), manager, health, "can0")
        self.assertEqual(manager.started, ["record", "livox", "static_tf", "cloud_filter", "fastlio", "fusion", "scan", "driver", "hardware"])
        hardware = manager.events[-1][1]
        self.assertIn("ctrl_gear:=6", hardware)
        self.assertIn("start_planner:=true", hardware)
        self.assertIn("speed_limit:=0.18", hardware)
        self.assertFalse(any(command[0] == "rosservice" for _, command in manager.events))

    def test_bridge_only_and_partial_existing_tf(self):
        manager = FakeManager()
        health = FakeHealth(manager)
        health.statics.add(("body", "base_link"))
        with patch.object(b, "configure_can"):
            b.bringup(self.opts("--bridge-only", "--no-record"), manager, health, "can2")
        commands = dict(manager.events)
        self.assertIn("publish_body_to_base:=false", commands["static_tf"])
        self.assertIn("publish_map_to_camera_init:=true", commands["static_tf"])
        self.assertIn("start_planner:=false", commands["hardware"])
        self.assertIn("command_topic:=/fw_mini/test_cmd", commands["hardware"])
        self.assertNotIn("record", manager.started)

    def test_navigation_does_not_accumulate_pcd_unless_requested(self):
        for flags, expected in (((), "save_pcd:=false"), (("--save-pcd",), "save_pcd:=true")):
            opts=self.opts(*flags)
            command=b.commands(opts, Path('/tmp/not-created'))['fastlio']
            self.assertEqual(command[:3],['roslaunch','neupan_cpp_ros1','fw_mini_fastlio.launch'])
            self.assertIn(expected,command)

    def test_reused_fastlio_with_different_pcd_mode_stops_before_driver(self):
        manager=FakeManager();health=FakeHealth(manager);node=health.node
        health.node=lambda name:name=='/laserMapping' or node(name)
        health.param=lambda name,default=None:True if name=='/pcd_save/pcd_save_en' else default
        with self.assertRaisesRegex(b.BringupError,'PCD保存开关'):
            b.bringup(self.opts(),manager,health,'can0')
        self.assertNotIn('driver',manager.started)
        self.assertNotIn('hardware',manager.started)

    def test_raw_livox_monitor_rejects_other_ros_message_types(self):
        health=b.RosHealth.__new__(b.RosHealth)
        health.lock=threading.Lock();health.samples={}
        for header in (None,{}, {'type':'sensor_msgs/PointCloud2'}):
            health._callback(SimpleNamespace(_connection_header=header),'/livox/lidar')
            self.assertNotIn('/livox/lidar',health.samples)
        packet=SimpleNamespace(_connection_header={'type':'livox_ros_driver2/CustomMsg'})
        health._callback(packet,'/livox/lidar')
        self.assertIs(health.samples['/livox/lidar'][0],packet)

    def test_perception_preview_never_configures_can_or_starts_controls(self):
        manager=FakeManager();health=FakeHealth(manager)
        with patch.object(b,'configure_can',side_effect=AssertionError('CAN must not be configured')):
            b.bringup(self.opts('--perception-only'),manager,health,None)
        self.assertEqual(manager.started,['record','livox','static_tf','cloud_filter','fastlio','fusion','scan','confirmation'])

    def test_global_mapping_preview_starts_mapping_without_controls(self):
        manager=FakeManager();health=FakeHealth(manager)
        with patch.object(b,'configure_can',side_effect=AssertionError('CAN must not be configured')):
            b.bringup(self.opts('--perception-only','--global-navigation'),manager,health,None)
        self.assertIn('global',manager.started)
        self.assertNotIn('driver',manager.started)
        self.assertNotIn('hardware',manager.started)

    def test_2861_uses_one_profile_and_private_nodes(self):
        opts = self.opts("--aligned-2861", "--global-navigation")
        plan = b.commands(opts, Path("/tmp/not-created"))
        self.assertEqual(opts.profile, "config/fw_mini_2861_field.yaml")
        self.assertEqual(opts.speed_limit, .82)
        for component in ("global", "hardware"):
            self.assertIn("config_file:=" + str(opts.package_root/opts.profile), plan[component])
        for component in ("fusion", "global", "hardware"):
            self.assertIn("python_prefix:=" + str(opts.package_root.parent/"script/python_2861.sh"),
                          plan[component])
        self.assertIn("speed_limit:=0.82", plan["hardware"])
        self.assertIn("aligned_2861:=true", plan["hardware"])
        self.assertNotIn("aligned_2861:=true", b.commands(self.opts(), Path("/tmp"))["hardware"])

    def test_2861_rejects_incompatible_flags_and_legacy_speed_override(self):
        for args in (("--aligned-2861",), ("--speed-limit", ".82"),
                     ("--direct-goal",),
                     ("--aligned-2861","--direct-goal","--global-navigation"),
                     ("--aligned-2861","--direct-goal","--map-file","/tmp/demo.yaml"),
                     ("--aligned-2861","--direct-goal","--bridge-only"),
                     ("--aligned-2861","--global-navigation","--build-map"),
                     ("--aligned-2861","--global-navigation","--build-map","--perception-only","--map-file","old.yaml"),
                     ("--aligned-2861","--global-navigation","--lidar-only"),
                     ("--aligned-2861","--global-navigation","--speed-limit",".9")):
            with self.subTest(args=args), contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                self.opts(*args)

    def test_2861_direct_uses_goal_instead_of_global_path(self):
        slow = self.opts("--aligned-2861","--direct-goal","--speed-limit","0.12")
        self.assertIn("speed_limit:=0.12", b.commands(slow,Path("/tmp"))["hardware"])
        manager = FakeManager()
        opts = self.opts("--aligned-2861", "--direct-goal")
        with patch.object(b, "configure_can"):
            b.bringup(opts, manager, FakeHealth(manager), "can0")
        plan = dict(manager.events)
        self.assertNotIn("global", plan)
        self.assertIn("direct_goal:=true", plan["hardware"])
        self.assertIn("aligned_2861:=true", plan["hardware"])
        self.assertIn("publish_map_to_camera_init:=true", plan["static_tf"])
        self.assertIn("fusion", plan)

    def test_2861_saved_map_requires_selection_and_localization(self):
        with tempfile.TemporaryDirectory() as tmp, patch.dict(os.environ, {"HOME": tmp}):
            from save_fw_mini_2861_map import selection_file
            flags = ("--aligned-2861", "--global-navigation", "--saved-map")
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                self.opts(*flags)
            selection_file().parent.mkdir(parents=True)
            selection_file().write_text("/tmp/selected.yaml\n")
            opts = self.opts(*flags)
            self.assertEqual(opts.map_file, Path("/tmp/selected.yaml"))
            self.assertEqual(self.opts(*flags, "--map-file", "/tmp/other.yaml").map_file, Path("/tmp/other.yaml"))
            plan = b.commands(opts, Path(tmp))
            self.assertIn("localization_interlock:=true", plan["global"])
            self.assertIn("require_localization:=true", plan["hardware"])
            self.assertIn(str(opts.package_root/"rviz/fw_mini_hardware.rviz"), plan["rviz"])

    def test_2861_script_modes(self):
        here = Path(b.__file__).parent
        def preview(kind, *args):
            return subprocess.check_output([str(here/("start_fw_mini_2861"+kind+".sh")), *args,
                                            "--dry-run", "--rviz"], text=True)
        self.assertIn("[global]", preview(""))
        self.assertNotIn("[global]", preview("_direct"))
        self.assertIn("direct_goal:=true", preview("_direct"))
        building = preview("_map", "--build")
        self.assertIn("[global]", building)
        self.assertIn("fw_mini_hardware.rviz", building)
        for item in ("[driver]", "[hardware]"):
            self.assertNotIn(item, building)
        saved = preview("_map", "--dry-run", "--map-file", "/tmp/other.yaml")
        self.assertIn("map_file:=/tmp/other.yaml", saved)
        self.assertIn("publish_map_to_camera_init:=false", saved)

    def test_2861_preview_never_reaches_can(self):
        manager = FakeManager()
        opts = self.opts("--aligned-2861", "--perception-only", "--global-navigation")
        with patch.object(b, "configure_can", side_effect=AssertionError("unexpected CAN")):
            b.bringup(opts, manager, FakeHealth(manager), None)
        self.assertIn("global", manager.started)
        self.assertFalse({"hardware","driver","confirmation"}.intersection(manager.started))

    def test_global_mode_uses_smooth_hardware_profile_and_path_watchdog(self):
        opts=self.opts('--global-navigation');commands=b.commands(opts,Path('/tmp/not-created'))
        self.assertIn('external_path_timeout:=1.2',commands['hardware'])
        self.assertIn('config_file:='+str(opts.package_root/b.NAVIGATION_PROFILE),commands['hardware'])

    def test_indoor_v7_uses_one_profile_across_navigation_and_bridge(self):
        import yaml
        for flags in ([], ['--global-navigation']):
            opts = self.opts('--indoor-v7', *flags)
            self.assertEqual(opts.profile, b.INDOOR_V7_PROFILE)
            profile = opts.package_root / opts.profile
            cfg = yaml.safe_load(profile.read_text())
            self.assertEqual(cfg['local_avoidance']['passage_width'], 1.2)
            self.assertEqual(cfg['robot']['max_speed'], [0.18, 0.4])
            plan = b.commands(opts, Path('/tmp/not-created'))
            for name in ('hardware', 'global'):
                self.assertIn('config_file:=' + str(profile), plan[name])
            self.assertIn('ctrl_gear:=6', plan['hardware'])
            self.assertIn('speed_limit:=0.18', plan['hardware'])
        self.assertEqual(self.opts().profile, b.PROFILE)
        self.assertEqual(self.opts('--global-navigation').profile, b.NAVIGATION_PROFILE)

    def test_v11_interface_uses_the_v7_chassis_limits(self):
        import yaml
        for flags in ([], ['--global-navigation']):
            opts = self.opts('--v11-f04', *flags)
            self.assertEqual(opts.profile, b.V11_F04_PROFILE)
            path = opts.package_root / opts.profile
            cfg = yaml.safe_load(path.read_text())
            old = yaml.safe_load((opts.package_root / b.INDOOR_V7_PROFILE).read_text())
            sim = yaml.safe_load((opts.package_root / 'test/data/fw_mini_speed_v11_ipc_sim.yaml').read_text())
            for key in ('ref_speed','robot'):
                self.assertEqual(cfg[key], old[key])
            for key in ('steering_rate','wheel_speed_limit','braking_acceleration','reaction_time',
                        'linear_jerk','angular_jerk','command_linear_jerk','command_angular_jerk'):
                self.assertEqual(cfg['dual_ackermann'][key],old['dual_ackermann'][key])
            for key in ('receding','step_time','control_period','pan','adjust','dynamic_avoidance','local_avoidance'):
                self.assertEqual(cfg[key],sim[key])
            plan = b.commands(opts, Path('/tmp/not-created'))
            for name in ('global','hardware'):
                self.assertIn('config_file:='+str(path), plan[name])
            self.assertIn('speed_limit:=0.18',plan['hardware'])

    def test_map_storage_paths_are_independent_of_run_logs(self):
        opts=self.opts('--global-navigation','--map-2d-dir','/tmp/floor2d','--map-3d-dir','/tmp/floor3d')
        command=b.commands(opts,Path('/tmp/logs'))['global']
        self.assertIn('map_output:=/tmp/floor2d',command)
        self.assertIn('map_3d_output:=/tmp/floor3d',command)

    def test_loading_never_publishes_the_old_static_lio_origin(self):
        manager=FakeManager();health=FakeHealth(manager)
        opts=self.opts('--global-navigation','--map-file','/tmp/floor.yaml')
        with patch.object(b,'configure_can'):
            b.bringup(opts,manager,health,'can0')
        commands=dict(manager.events)
        self.assertIn('publish_map_to_camera_init:=false',commands['static_tf'])
        self.assertIn('publish_body_to_base:=true',commands['static_tf'])
        self.assertIn('map_file:=/tmp/floor.yaml',commands['global'])
        self.assertFalse(any(c[0]=='rosservice' for _,c in manager.events))

    def test_loading_rejects_an_existing_map_to_lio_transform(self):
        manager=FakeManager();health=FakeHealth(manager)
        health.transform=lambda *args:object()
        with self.assertRaisesRegex(b.BringupError,'已有map'):
            b.bringup(self.opts('--global-navigation','--map-file','/tmp/floor.yaml'),manager,health,'can0')
        self.assertEqual(manager.started,[])

    def test_environment_retains_sensor_and_driver_overlays(self):
        with tempfile.TemporaryDirectory() as tmp:
            sources = []
            for name in ("sensor", "driver", "neupan"):
                path = Path(tmp) / (name + ".bash")
                path.write_text("export ROS_VERSION=1 ROS_DISTRO=noetic\nexport ROS_PACKAGE_PATH=/%s/src\n"
                                "export PYTHONPATH=/%s/python\n" % (name, name))
                sources.append(path)
            with patch.dict(os.environ, {"ROS_VERSION": "1", "ROS_PACKAGE_PATH": "/noetic/share"}):
                loaded = b.load_environment(self.opts(), sources)
            self.assertEqual(loaded["ROS_PACKAGE_PATH"], "/neupan/src:/driver/src:/sensor/src:/noetic/share")
            self.assertTrue(loaded["PYTHONPATH"].startswith("/neupan/python:/driver/python:/sensor/python"))

    def test_version_mismatch_fails_before_any_start(self):
        def rospack(cmd):
            return "/tmp/some_other_neupan" if cmd[-1] == "neupan_cpp_ros1" else "/tmp/ros-package"
        with patch.object(b.shutil, "which", return_value="/bin/available"), \
                patch.object(b, "run_capture", side_effect=rospack):
            with self.assertRaisesRegex(b.BringupError, "版本路径不一致"):
                b.preflight(self.opts())

    def test_shutdown_only_signals_owned_groups_and_control_first(self):
        with tempfile.TemporaryDirectory() as tmp:
            manager = b.Supervisor(Path(tmp))
            manager.children = {name: SimpleNamespace(pid=pid, poll=lambda: 0)
                                for name, pid in (("record", 60001), ("hardware", 60002), ("driver", 60003))}
            manager.reused = ["master", "livox", "fastlio"]
            seen = []
            def killpg(pid, sig):
                if sig == 0:
                    raise ProcessLookupError
                seen.append((pid, sig))
            with patch.object(b.os, "killpg", side_effect=killpg), contextlib.redirect_stdout(io.StringIO()):
                manager.close()
            self.assertEqual(seen, [(60002, signal.SIGINT), (60003, signal.SIGINT), (60001, signal.SIGINT)])

    def test_runtime_probe_failure_still_stops_and_reports_the_channel(self):
        manager = SimpleNamespace(check=lambda: None)
        status = SimpleNamespace(name='FW-mini fusion', level=1, message='missing TF or probe data', values=[
            SimpleNamespace(key=k, value=v) for k, v in dict(
                pose_valid='True', front='no_target', rear='unknown', echo_age_s='0.17').items()])
        health = SimpleNamespace(sample=lambda topic: (SimpleNamespace(status=[status]), 0, 1))
        with self.assertRaisesRegex(b.BringupError, 'pose_valid=True front=no_target rear=unknown'):
            b.monitor(manager, health, self.opts('--aligned-2861', '--direct-goal'))
        self.assertIn('未收到', b.fusion_fault(None))

    def test_2861_interference_keeps_ui_only_with_bridge_interlock(self):
        manager = FakeManager()
        manager.started = ["hardware"]
        health = FakeHealth(manager)
        msg = SimpleNamespace(status=[SimpleNamespace(level=1, name="FW-mini fusion",
                              message="A22 interference", values=[])])
        health.sample = lambda topic: (msg, 0., 3)
        manager.check = lambda: None
        opts = self.opts("--aligned-2861", "--direct-goal")
        with self.assertRaises(b.BringupError):
            b.monitor(manager, health, opts)
        health.param = lambda name, default: name == "/fw_mini_bridge/require_fusion"
        with patch.object(b.time, 'sleep', side_effect=StopIteration), self.assertRaises(StopIteration):
            b.monitor(manager, health, opts)
        msg.status[0].message = "missing TF or probe data"
        with self.assertRaises(b.BringupError):
            b.monitor(manager, health, opts)

    def test_runtime_data_loss_ends_supervision(self):
        manager = SimpleNamespace(check=lambda: None)
        health = SimpleNamespace(fresh=lambda *args, **kwargs: False,
                                 sample=lambda topic: (SimpleNamespace(status=[SimpleNamespace(level=0)]),0,0))
        with self.assertRaisesRegex(b.BringupError, "数据中断"):
            b.monitor(manager, health, self.opts())

    def test_shutdown_closes_global_and_future_helpers_before_master(self):
        with tempfile.TemporaryDirectory() as tmp:
            manager=b.Supervisor(Path(tmp))
            manager.children={name:SimpleNamespace(pid=pid,poll=lambda:0) for name,pid in
                [('master',60001),('global',60002),('future_localization_helper',60003)]}
            seen=[]
            def signal_group(pid, sig):
                if sig==0:raise ProcessLookupError
                seen.append(pid)
            with patch.object(b.os,'killpg',side_effect=signal_group),contextlib.redirect_stdout(io.StringIO()):
                manager.close()
            self.assertEqual(seen,[60002,60003,60001])

    def test_roslaunch_style_child_session_is_still_owned(self):
        child = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(30)"],
                                 start_new_session=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        try:
            self.assertNotEqual(os.getpgid(child.pid), os.getpgrp())
            self.assertTrue(b.is_descendant(child.pid, os.getpid()))
            self.assertFalse(b.is_descendant(os.getpid(), child.pid))
            self.assertIn(child.pid, b.descendant_groups(os.getpid()))
            health = b.RosHealth.__new__(b.RosHealth)
            health.master = SimpleNamespace(lookupNode=lambda name: "http://127.0.0.1:9999")
            health.rospy = SimpleNamespace(get_name=lambda: "/offline_bringup_test")
            with patch.object(b, "rpc", return_value=SimpleNamespace(getPid=lambda _: [1, "", child.pid])), \
                    patch.object(b.subprocess, "run", return_value=SimpleNamespace(returncode=0)) as call:
                health.disable_owned_bridge(os.getpid(), lambda _: None)
                self.assertEqual(call.call_args.args[0][-1], "data: false")
            with patch.object(b, "rpc", return_value=SimpleNamespace(getPid=lambda _: [1, "", os.getpid()])), \
                    patch.object(b.subprocess, "run") as call:
                health.disable_owned_bridge(child.pid, lambda _: None)
                call.assert_not_called()
        finally:
            child.terminate()
            child.wait(timeout=3)

    def test_remote_unreachable_master_never_spawns_local_core(self):
        with self.assertRaises(b.BringupError):
            b.master_port("http://192.0.2.123:11311")


if __name__ == "__main__":
    unittest.main()
