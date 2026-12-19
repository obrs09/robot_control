#!/usr/bin/env python3
"""Run GUI applications in one local X11 desktop to avoid WSLg multiwindow hangs."""
import json
import os
from pathlib import Path
import secrets
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET


def stop_process(process, first_signal=signal.SIGTERM):
    if process is None or process.poll() is not None:
        return
    for sig, timeout in ((first_signal, 15), (signal.SIGTERM, 4), (signal.SIGKILL, 2)):
        try:
            if sig == signal.SIGINT:
                # ROS launch forwards SIGINT to its children itself.
                process.send_signal(sig)
            else:
                os.killpg(process.pid, sig)
            process.wait(timeout=timeout)
            return
        except ProcessLookupError:
            return
        except subprocess.TimeoutExpired:
            pass


def window_layout(path):
    namespace = 'http://openbox.org/3.4/rc'
    ET.register_namespace('', namespace)
    tag = lambda name: '{' + namespace + '}' + name
    tree = ET.parse('/etc/xdg/openbox/rc.xml')
    applications = tree.getroot().find(tag('applications'))
    # Gazebo enforces a 1000 px minimum width; leave both viewers visible.
    for title, x, width in (('Gazebo*', 0, 1000), ('*RViz*', 1020, 800)):
        app = ET.SubElement(applications, tag('application'), {'title': title})
        position = ET.SubElement(app, tag('position'), {'force': 'yes'})
        ET.SubElement(position, tag('x')).text = str(x)
        ET.SubElement(position, tag('y')).text = '0'
        ET.SubElement(position, tag('monitor')).text = '1'
        size = ET.SubElement(app, tag('size'))
        ET.SubElement(size, tag('width')).text = str(width)
        ET.SubElement(size, tag('height')).text = '860'
    tree.write(path, encoding='utf-8', xml_declaration=True)


def main():
    command = sys.argv[1:]
    if command[:1] == ['--']:
        command = command[1:]
    if not command:
        print('Usage: run_gui_desktop.py COMMAND [ARG ...]', file=sys.stderr)
        return 2
    for executable in ('Xephyr', 'openbox', 'xauth', 'xdpyinfo'):
        if not shutil.which(executable):
            print('Install GUI support: sudo apt install xserver-xephyr openbox xauth x11-utils', file=sys.stderr)
            return 2
    host_environment = os.environ.copy()
    if not host_environment.get('DISPLAY'):
        print('No host DISPLAY is available. Start this from the Ubuntu WSL terminal.', file=sys.stderr)
        return 2
    display_number = next((n for n in range(77, 100)
                           if not Path(f'/tmp/.X11-unix/X{n}').exists()
                           and not Path(f'/tmp/.X{n}-lock').exists()), None)
    if display_number is None:
        print('No free local display in :77 through :99.', file=sys.stderr)
        return 2
    display = f':{display_number}'
    log_root = Path(os.environ.get('LIGHTING_GUI_LOG_DIR',
                                  str(Path.home() / '.cache/lighting_robot/gui')))
    logs = log_root / f'{time.strftime("%Y%m%d-%H%M%S")}-{os.getpid()}'
    logs.mkdir(parents=True, exist_ok=True)
    processes = {'desktop': None, 'window_manager': None, 'application': None}
    stopping = False

    def request_stop(signum, frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    with tempfile.TemporaryDirectory(prefix='lighting_gui_') as temporary:
        auth_file = Path(temporary) / 'Xauthority'
        auth_file.touch(mode=0o600)
        subprocess.run(['xauth', '-f', str(auth_file), 'add', display,
                        'MIT-MAGIC-COOKIE-1', secrets.token_hex(16)], check=True)
        config = Path(temporary) / 'openbox.xml'
        window_layout(config)
        gui_environment = dict(host_environment, DISPLAY=display, XAUTHORITY=str(auth_file),
                               QT_QPA_PLATFORM='xcb', LIBGL_ALWAYS_SOFTWARE='1',
                               LIGHTING_COMPAT_GUI='1',
                               LIGHTING_HOST_DISPLAY=host_environment['DISPLAY'],
                               LIGHTING_HOST_XAUTHORITY=host_environment.get('XAUTHORITY', ''))
        result = 1
        with (logs / 'desktop.log').open('w') as desktop_log, (logs / 'window_manager.log').open('w') as wm_log:
            try:
                processes['desktop'] = subprocess.Popen(
                    ['Xephyr', display, '-screen', '1840x900', '-resizeable', '-no-host-grab',
                     '-nolisten', 'tcp', '-auth', str(auth_file), '-title', 'Lighting Robot - Gazebo and RViz'],
                    env=host_environment, stdout=desktop_log, stderr=subprocess.STDOUT, start_new_session=True)
                deadline = time.monotonic() + 12
                while not stopping:
                    if processes['desktop'].poll() is not None:
                        raise RuntimeError(f'Display failed to start. See {logs}')
                    try:
                        ready = subprocess.run(['xdpyinfo'], env=gui_environment,
                                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                               timeout=1).returncode == 0
                    except subprocess.TimeoutExpired:
                        ready = False
                    if ready:
                        break
                    if time.monotonic() > deadline:
                        raise RuntimeError(f'Display startup timed out. See {logs}')
                    time.sleep(.1)
                if not stopping:
                    processes['window_manager'] = subprocess.Popen(
                        ['openbox', '--config-file', str(config)], env=gui_environment,
                        stdout=wm_log, stderr=subprocess.STDOUT, start_new_session=True)
                    time.sleep(.4)
                    print(f'Compatibility desktop ready. Close its outer window or press Ctrl+C to stop. Logs: {logs}', flush=True)
                    processes['application'] = subprocess.Popen(command, env=gui_environment, start_new_session=True)
                    while not stopping:
                        if processes['application'].poll() is not None:
                            result = processes['application'].returncode
                            break
                        if processes['desktop'].poll() is not None:
                            result = 0
                            break
                        if processes['window_manager'].poll() is not None:
                            raise RuntimeError(f'Window manager exited. See {logs}')
                        time.sleep(.2)
                if stopping:
                    result = 0
            except (OSError, RuntimeError) as error:
                print(str(error), file=sys.stderr)
            finally:
                stop_process(processes['application'], signal.SIGINT)
                stop_process(processes['window_manager'])
                stop_process(processes['desktop'])
                (logs / 'session.json').write_text(json.dumps({
                    'display': display, 'exit_code': result,
                    'processes': {name: {'pid': proc.pid, 'exit_code': proc.poll()}
                                  for name, proc in processes.items() if proc is not None}
                }, indent=2))
    return result


if __name__ == '__main__':
    sys.exit(main())
