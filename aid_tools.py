import time
import numpy as np
import platform
import os
from collections import deque

# =============================================================================
# Latency tracking class

class LatencyTracker:
    """
    Tracks runtime and per-iteration latency for freq_map_cb.
    Use start_iteration() at the start of the callback, end_iteration() at the end.
    Call plot_results() when done to show seaborn visualization.
    """
    def __init__(self, plot_on_exit=True):
        self.script_start = time.perf_counter()
        self.iter_start = None
        self.latencies_ms = []      # ms per iteration
        self.elapsed_at_iter = []   # elapsed time from script start when each iter ran
        self.plot_on_exit = plot_on_exit

    def start_iteration(self):
        self.iter_start = time.perf_counter()

    def end_iteration(self):
        if self.iter_start is not None:
            t_end = time.perf_counter()
            latency_s = t_end - self.iter_start
            self.latencies_ms.append(latency_s * 1000)
            self.elapsed_at_iter.append((t_end - self.script_start) * 1000)
            self.iter_start = None

    def get_stats(self):
        if not self.latencies_ms:
            return None
        arr = np.array(self.latencies_ms)
        return {
            'mean_ms': float(np.mean(arr)),
            'std_ms': float(np.std(arr)),
            'min_ms': float(np.min(arr)),
            'max_ms': float(np.max(arr)),
            'median_ms': float(np.median(arr)),
            'count': len(arr),
            'total_runtime_ms': (time.perf_counter() - self.script_start) * 1000,
        }

    def print_report(self):
        stats = self.get_stats()
        if stats is None:
            print("LatencyTracker: No data recorded.")
            return
        print("\n--- Latency Report (freq_map_cb iterations) ---")
        print(f"  Iterations:     {stats['count']}")
        print(f"  Mean latency:  {stats['mean_ms']:.2f} ms")
        print(f"  Std dev:       {stats['std_ms']:.2f} ms")
        print(f"  Min / Max:     {stats['min_ms']:.2f} / {stats['max_ms']:.2f} ms")
        print(f"  Median:        {stats['median_ms']:.2f} ms")
        print(f"  Total runtime: {stats['total_runtime_ms']:.0f} ms")
        print("-----------------------------------------------\n")

    def plot_results(self):
        """Plot latency over iterations and distribution using seaborn."""
        if not self.latencies_ms:
            print("LatencyTracker: No data to plot.")
            return
        try:
            import seaborn as sns
            import matplotlib.pyplot as plt
        except ImportError as e:
            print(f"LatencyTracker: seaborn/matplotlib required for plotting: {e}")
            return

        fig, axes = plt.subplots(2, 1, figsize=(10, 8))

        # 1. Latency over iterations (time series)
        ax1 = axes[0]
        ax1.plot(self.elapsed_at_iter, self.latencies_ms, alpha=0.7, linewidth=0.8)
        ax1.set_xlabel('Elapsed time (ms)')
        ax1.set_ylabel('Iteration latency (ms)')
        ax1.set_title('freq_map_cb Latency Over Time')
        ax1.grid(True, alpha=0.3)

        # 2. Distribution (histogram / KDE)
        ax2 = axes[1]
        sns.histplot(self.latencies_ms, kde=True, ax=ax2, color='steelblue', edgecolor='white')
        ax2.axvline(np.mean(self.latencies_ms), color='red', linestyle='--', label=f'Mean: {np.mean(self.latencies_ms):.2f} ms')
        ax2.set_xlabel('Latency (ms)')
        ax2.set_ylabel('Count')
        ax2.set_title('Latency Distribution')
        ax2.legend()
        ax2.grid(True, alpha=0.3)

        plt.tight_layout()
        plt.show()


'''

# Latency / runtime tracking (freq_map_cb iterations)
enable_latency_tracking = True   # Record time.perf_counter for each callback
plot_latency_results = True       # Show seaborn plot of latencies when script ends

# Example usage
# Latency tracker analysis

# End iteration
if latency_tracker:
    latency_tracker.end_iteration()

# Start iteration
if latency_tracker:
    latency_tracker.start_iteration()

# Latency report and optional seaborn plot
if latency_tracker:
    latency_tracker.print_report()
if latency_tracker.plot_on_exit:
        latency_tracker.plot_results()
'''

class PipelineLagMonitor:
    """
    Monitors the real pipeline lag between camera event timestamps and wall-clock time.

    lag_ms = wall_clock_elapsed_ms - camera_time_elapsed_ms

    A positive and growing lag means the PC cannot keep up with the incoming event rate.
    Includes adaptive skipping: when lag exceeds `lag_threshold_ms`, the monitor signals
    the caller to skip heavy processing until the lag drops below `recovery_threshold_ms`.
    """

    def __init__(self,
                 lag_threshold_ms: float = 50.0,
                 recovery_threshold_ms: float = None,
                 history_size: int = 500,
                 print_interval: int = 100):
        """
        lag_threshold_ms    : lag (ms) at which adaptive skipping starts.
        recovery_threshold_ms: lag (ms) at which skipping stops (hysteresis).
                               Defaults to lag_threshold_ms * 0.4.
        history_size        : rolling window length for lag history.
        print_interval      : print a summary every N *processed* (non-skipped) iterations.
        """
        self.lag_threshold_ms = lag_threshold_ms
        self.recovery_threshold_ms = (
            recovery_threshold_ms if recovery_threshold_ms is not None
            else lag_threshold_ms * 0.4
        )
        self.history_size = history_size
        self.print_interval = print_interval

        self._wall_t0 = None        # perf_counter at first event chunk
        self._camera_t0 = None      # camera timestamp (us) at first event chunk
        self._recovering = False    # True while actively skipping to drain backlog

        self._total_iterations = 0
        self._total_skipped = 0
        self._processed_since_print = 0

        self.lag_history_ms = deque(maxlen=history_size)
        self.lag_times_s = deque(maxlen=history_size)   # wall time of each measurement

    # ------------------------------------------------------------------
    @property
    def current_lag_ms(self):
        return float(self.lag_history_ms[-1]) if self.lag_history_ms else 0.0

    @property
    def mean_lag_ms(self):
        return float(np.mean(self.lag_history_ms)) if self.lag_history_ms else 0.0

    # ------------------------------------------------------------------
    def update(self, evs):
        """
        Call once per event chunk at the top of the main loop.

        Returns
        -------
        (lag_ms, should_skip)
            lag_ms      : current pipeline lag in milliseconds.
            should_skip : if True, skip calling heavy algorithms for this chunk.
        """
        self._total_iterations += 1

        if len(evs) == 0:
            return 0.0, False

        now = time.perf_counter()
        event_ts_us = int(evs['t'][-1])

        # Initialise reference on first valid chunk
        if self._wall_t0 is None:
            self._wall_t0 = now
            self._camera_t0 = event_ts_us
            return 0.0, False

        wall_elapsed_ms = (now - self._wall_t0) * 1_000.0
        camera_elapsed_ms = (event_ts_us - self._camera_t0) / 1_000.0
        lag_ms = wall_elapsed_ms - camera_elapsed_ms

        self.lag_history_ms.append(lag_ms)
        self.lag_times_s.append(now - self._wall_t0)

        # ---- adaptive skip decision (threshold + hysteresis) ----
        if self._recovering:
            if lag_ms < self.recovery_threshold_ms:
                self._recovering = False
            else:
                self._total_skipped += 1
                return lag_ms, True

        if lag_ms > self.lag_threshold_ms:
            self._recovering = True
            self._total_skipped += 1
            return lag_ms, True

        # ---- periodic console summary ----
        self._processed_since_print += 1
        if self._processed_since_print >= self.print_interval:
            self._processed_since_print = 0
            print(
                f"[PipelineLag] lag={lag_ms:.1f} ms  "
                f"mean={self.mean_lag_ms:.1f} ms  "
                f"skipped={self._total_skipped}/{self._total_iterations} chunks "
                f"({100.0 * self._total_skipped / max(1, self._total_iterations):.1f}%)"
            )

        return lag_ms, False

    # ------------------------------------------------------------------
    def get_stats(self):
        if not self.lag_history_ms:
            return None
        arr = np.array(self.lag_history_ms)
        return {
            'current_ms':    float(arr[-1]),
            'mean_ms':       float(np.mean(arr)),
            'max_ms':        float(np.max(arr)),
            'min_ms':        float(np.min(arr)),
            'total_chunks':  self._total_iterations,
            'skipped_chunks': self._total_skipped,
            'skip_rate_pct': 100.0 * self._total_skipped / max(1, self._total_iterations),
        }

    def print_report(self):
        stats = self.get_stats()
        if stats is None:
            print("PipelineLagMonitor: No data recorded.")
            return
        print("\n--- Pipeline Lag Report ---")
        print(f"  Current lag:   {stats['current_ms']:.1f} ms")
        print(f"  Mean lag:      {stats['mean_ms']:.1f} ms")
        print(f"  Max lag:       {stats['max_ms']:.1f} ms")
        print(f"  Min lag:       {stats['min_ms']:.1f} ms")
        print(f"  Total chunks:  {stats['total_chunks']}")
        print(f"  Skipped:       {stats['skipped_chunks']}  "
              f"({stats['skip_rate_pct']:.1f}% of all chunks)")
        print("---------------------------\n")

    def plot_results(self):
        """Plot pipeline lag over time with threshold lines."""
        if not self.lag_history_ms:
            print("PipelineLagMonitor: No data to plot.")
            return
        try:
            import matplotlib.pyplot as plt
        except ImportError:
            print("PipelineLagMonitor: matplotlib required for plotting.")
            return

        times = np.array(self.lag_times_s)
        lags  = np.array(self.lag_history_ms)

        fig, ax = plt.subplots(figsize=(12, 4))
        ax.plot(times, lags, linewidth=0.8, alpha=0.85, color='steelblue', label='lag')
        ax.axhline(self.lag_threshold_ms, color='red', linestyle='--',
                   label=f'Skip threshold ({self.lag_threshold_ms:.0f} ms)')
        ax.axhline(self.recovery_threshold_ms, color='orange', linestyle=':',
                   label=f'Recovery threshold ({self.recovery_threshold_ms:.0f} ms)')
        ax.set_xlabel('Wall-clock time (s)')
        ax.set_ylabel('Pipeline lag (ms)')
        ax.set_title('Camera → PC Pipeline Lag Over Time')
        ax.legend()
        ax.grid(True, alpha=0.3)
        plt.tight_layout()
        plt.show()


def set_high_priority():
    system = platform.system()
    try:
        if system == "Windows":
            import ctypes
            # Set process priority to HIGH
            # 0x00000080 is HIGH_PRIORITY_CLASS
            ctypes.windll.kernel32.SetPriorityClass(ctypes.windll.kernel32.GetCurrentProcess(), 0x00000080)
            # Optional: Set Windows Timer Resolution to 1ms
            ctypes.windll.winmm.timeBeginPeriod(1)
            print("Priority set to High (Windows)")
        else:
            # Linux/Mac use 'nice' values (-20 is highest, 19 is lowest)
            os.nice(-10)
            print("Priority set to High (Unix)")
    except Exception as e:
        print(f"Could not set priority: {e} (Try running as Administrator/Sudo)")

#=================================================================================
# Set high priority to the process  
#=================================================================================
'''
# Example usage
set_high_priority()
'''