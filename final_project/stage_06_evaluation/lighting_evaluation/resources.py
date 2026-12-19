"""Process-tree CPU and summed RSS. RSS can count shared pages more than once."""
import os
import time
import psutil
from .processes import identity


class ResourceMonitor:
    def __init__(self):
        self.root = psutil.Process(os.getpid())
        self.previous = {}
        self.last = time.monotonic()

    def sample(self):
        now = time.monotonic()
        cpu, rss, count, viewers = 0., 0, 0, []
        current = {}
        for process in [self.root, *self.root.children(recursive=True)]:
            try:
                with process.oneshot():
                    key = (process.pid, identity(process.pid)['start_ticks'])
                    times = process.cpu_times()
                    total = times.user+times.system
                    current[key] = total
                    # New children started after the prior sample contribute
                    # all CPU accumulated since they were created.
                    cpu += max(0., total-self.previous.get(key, total if not self.previous else 0.))
                    rss += process.memory_info().rss
                    count += 1
                    command = process.cmdline()
                    if any('rviz2' == os.path.basename(v) or 'Xephyr' == os.path.basename(v) for v in command) or ('gazebo' in command and '-g' in command):
                        viewers.append(process.pid)
            except (OSError, psutil.NoSuchProcess, psutil.AccessDenied):
                continue
        value = {'wall': now, 'cpu_core_percent': 100*cpu/max(now-self.last, .001),
                 'rss_mib': rss/1024**2, 'processes': count, 'viewer_pids': viewers}
        self.last, self.previous = now, current
        return value
