# Copyright (c) Prophesee S.A.
#
# Camera biases configuration module.
# Import this module and call setup_camera_with_biases() to open a live camera
# with the configured bias values applied.

"""
Camera biases configuration for Metavision event cameras.

Modify the bias values below to tune the sensor behavior.
Each bias controls a different aspect of the pixel circuitry.

Usage:
    from camera_biases import setup_camera_with_biases, print_biases

    device = setup_camera_with_biases()   # opens camera and applies biases
    print_biases(device)                  # prints all current bias values

Additional HAL facilities (Anti-flicker, ROI, ERC, Event Trail Filter) are
available via dedicated setup functions. Note: Anti-flicker, ERC, and Event
Trail Filter require Gen4.1, IMX636, or GenX320 sensors.

Example - configure all facilities:
    from metavision_hal import I_AntiFlickerModule, I_ROI, I_EventTrailFilterModule
    from camera_biases import open_camera, setup_antiflicker, setup_roi, setup_erc, setup_event_trail_filter

    device = open_camera()
    setup_antiflicker(device, enabled=True, mode=I_AntiFlickerModule.AntiFlickerMode.BandStop,
                      min_freq=45, max_freq=65, duty_cycle=50)
    setup_roi(device, mode=I_ROI.Mode.ROI, window=(0, 0, 640, 480))
    setup_erc(device, enabled=False)  # disable ERC to get full event rate
    setup_event_trail_filter(device, enabled=True,
                            filter_type=I_EventTrailFilterModule.Type.TRAIL, threshold_us=500)
"""

from metavision_hal import DeviceDiscovery


# ============================================================================
# CAMERA BIAS CONFIGURATION - Modify these values to tune sensor behavior
# ============================================================================

# Set to True to apply custom biases below. If False, camera defaults are used.
APPLY_CUSTOM_BIASES = True

# Camera serial number (empty string = first available camera)
CAMERA_SERIAL = ""

# bias_diff: Range (-25 to 23)
#   General differential threshold. Affects overall event sensitivity.
BIAS_DIFF = 0

# bias_diff_off: Range (-35 to 190)
#   Defines the contrast change (light-to-dark) required to generate an OFF event.
#   Decreasing -> more sensitive to darkening; Increasing -> less sensitive.
BIAS_DIFF_OFF = 0

# bias_diff_on: Range (-85 to 140)
#   Defines the contrast change (dark-to-light) required to generate an ON event.
#   Decreasing -> more sensitive (more events) but more noise;
#   Increasing -> less sensitive, less noise.
BIAS_DIFF_ON = 0

# bias_fo: Range (-35 to 55)
#   Controls bandwidth (how the camera filters rapid contrast changes).
#   Reducing -> reduces noise but limits capture of fast movements (increases latency).
BIAS_FO = 0

# bias_hpf: Range (0 to 120)
#   High-pass filter for slow contrast changes.
#   Raising -> removes low-frequency signals (background noise, slow motion)
#   but may lose relevant data.
BIAS_HPF = 120

# bias_refr: Range (-20 to 235)
#   Controls refractory period (time a pixel "sleeps" after firing an event).
#   Smaller value -> pixel is more sensitive to successive events.
BIAS_REFR = 0

# ============================================================================
# EXTRA HAL FACILITIES CONFIGURATION - Edit these values as needed
# ============================================================================

# Master toggles for each module.
APPLY_ANTIFLICKER = False
APPLY_ROI = False
APPLY_ERC = True
APPLY_EVENT_TRAIL_FILTER = True

# -------------------- Anti-flicker --------------------
# mode can be "BandStop" or "BandPass" (or None).
ANTIFLICKER_ENABLED = True
ANTIFLICKER_MODE = "BandStop" #"BandStop" or "BandPass"
ANTIFLICKER_MIN_FREQ = 95 #Hz. Minimum frequency of the band
ANTIFLICKER_MAX_FREQ = 110 #Hz. Maximum frequency of the band
ANTIFLICKER_DUTY_CYCLE = 50 #% Duty cycle of the band
ANTIFLICKER_START_THRESHOLD = 6 #number of bursts above which filtering starts (1-10)
ANTIFLICKER_STOP_THRESHOLD = 4 #number of bursts below which filtering stops (1-10)

# -------------------- ROI --------------------
# ROI_ENABLED: must be True to apply ROI (I_ROI.enable() - "Applies ROI" per API).
ROI_ENABLED = True
# ROI_MODE can be "ROI" or "RONI" (or None).
ROI_MODE = "ROI"
# (x, y, width, height) or None.
ROI_WINDOW = (500, 150, 300, 300)

# -------------------- ERC --------------------
ERC_ENABLED = True
# Set one of these (or None for both):
ERC_CD_EVENT_RATE = 8000000
ERC_CD_EVENT_COUNT = None

# -------------------- Event Trail Filter --------------------
# EVENT_TRAIL_FILTER_TYPE can be "TRAIL", "STC_CUT_TRAIL", "STC_KEEP_TRAIL" (or None).
EVENT_TRAIL_FILTER_ENABLED = True
EVENT_TRAIL_FILTER_TYPE = "STC_CUT_TRAIL"
EVENT_TRAIL_FILTER_THRESHOLD_US = 20000


# ============================================================================
# BIAS FUNCTIONS
# ============================================================================

def open_camera(serial=""):
    """
    Open a camera device.

    Args:
        serial: Camera serial number. Empty string opens the first available camera.

    Returns:
        device: The opened HAL device object.

    Raises:
        RuntimeError: If no camera is found.
    """
    device = DeviceDiscovery.open(serial if serial else CAMERA_SERIAL)
    if device is None:
        raise RuntimeError(
            f"Could not open camera (serial='{serial or CAMERA_SERIAL}'). "
            "Make sure the camera is connected."
        )
    return device


def apply_biases(device, bias_diff=None, bias_diff_off=None, bias_diff_on=None,
                 bias_fo=None, bias_hpf=None, bias_refr=None):
    """
    Apply bias values to an already-opened camera device.

    Each parameter defaults to the module-level configuration variable if not provided.

    Args:
        device: HAL device object (from open_camera or DeviceDiscovery.open).
        bias_diff:     Override for BIAS_DIFF.
        bias_diff_off: Override for BIAS_DIFF_OFF.
        bias_diff_on:  Override for BIAS_DIFF_ON.
        bias_fo:       Override for BIAS_FO.
        bias_hpf:      Override for BIAS_HPF.
        bias_refr:     Override for BIAS_REFR.

    Returns:
        biases: The I_LL_Biases facility object (for further manual tweaking if needed).
    """
    biases = device.get_i_ll_biases()

    values = {
        "bias_diff":     bias_diff     if bias_diff     is not None else BIAS_DIFF,
        "bias_diff_off": bias_diff_off if bias_diff_off is not None else BIAS_DIFF_OFF,
        "bias_diff_on":  bias_diff_on  if bias_diff_on  is not None else BIAS_DIFF_ON,
        "bias_fo":       bias_fo       if bias_fo       is not None else BIAS_FO,
        "bias_hpf":      bias_hpf      if bias_hpf      is not None else BIAS_HPF,
        "bias_refr":     bias_refr     if bias_refr     is not None else BIAS_REFR,
    }

    for name, value in values.items():
        biases.set(name, value)
        print(f"  Set {name} = {value}")

    return biases


def print_biases(device):
    """
    Print all current bias values from the camera.

    Args:
        device: HAL device object.
    """
    biases = device.get_i_ll_biases()
    biases_dict = biases.get_all_biases()
    print("Current camera biases:")
    for name, value in biases_dict.items():
        print(f"  {name} = {value}")


# ============================================================================
# ANTI-FLICKER (Gen4.1, IMX636, GenX320 only)
# ============================================================================

def setup_antiflicker(device, enabled=None, mode=None, min_freq=None, max_freq=None,
                      duty_cycle=None, start_threshold=None, stop_threshold=None):
    """
    Configure the Anti-flicker module to filter periodic light flicker (e.g. 50/60 Hz).

    Facility available on Gen4.1, IMX636, and GenX320 sensors only.
    Returns None if the facility is not available on this device.

    Args:
        device: HAL device object.
        enabled: If True, enable anti-flicker filtering. If False, disable.
        mode: I_AntiFlickerModule.AntiFlickerMode - BandStop or BandPass.
        min_freq: Lowest frequency of the band (Hz).
        max_freq: Highest frequency of the band (Hz).
        duty_cycle: Target duty cycle as percentage (0-100).
        start_threshold: Number of bursts above which filtering starts.
        stop_threshold: Number of bursts below which filtering stops.

    Returns:
        I_AntiFlickerModule or None if not available.
    """
    af = device.get_i_antiflicker_module()
    if af is None:
        print("  Anti-flicker: not available on this device")
        return None

    enabled = ANTIFLICKER_ENABLED if enabled is None else enabled
    mode = ANTIFLICKER_MODE if mode is None else mode
    min_freq = ANTIFLICKER_MIN_FREQ if min_freq is None else min_freq
    max_freq = ANTIFLICKER_MAX_FREQ if max_freq is None else max_freq
    duty_cycle = ANTIFLICKER_DUTY_CYCLE if duty_cycle is None else duty_cycle
    start_threshold = ANTIFLICKER_START_THRESHOLD if start_threshold is None else start_threshold
    stop_threshold = ANTIFLICKER_STOP_THRESHOLD if stop_threshold is None else stop_threshold

    if isinstance(mode, str):
        try:
            from metavision_hal import I_AntiFlickerModule
            mode = getattr(I_AntiFlickerModule.AntiFlickerMode, mode)
        except (ImportError, AttributeError) as e:
            raise ValueError(f"Invalid ANTIFLICKER_MODE '{mode}': {e}") from e

    if enabled is not None:
        if af.enable(enabled):
            print(f"  Anti-flicker: enabled={enabled}")
        else:
            print("  Anti-flicker: failed to set enabled state")

    if mode is not None:
        if af.set_filtering_mode(mode):
            print(f"  Anti-flicker: mode={mode}")
        else:
            print("  Anti-flicker: failed to set filtering mode")

    if min_freq is not None and max_freq is not None:
        if af.set_frequency_band(min_freq, max_freq):
            print(f"  Anti-flicker: frequency_band=({min_freq}, {max_freq}) Hz")
        else:
            print("  Anti-flicker: failed to set frequency band")

    if duty_cycle is not None:
        if af.set_duty_cycle(duty_cycle):
            print(f"  Anti-flicker: duty_cycle={duty_cycle}%")
        else:
            print("  Anti-flicker: failed to set duty cycle")

    if start_threshold is not None:
        if af.set_start_threshold(start_threshold):
            print(f"  Anti-flicker: start_threshold={start_threshold}")
        else:
            print("  Anti-flicker: failed to set start threshold")

    if stop_threshold is not None:
        if af.set_stop_threshold(stop_threshold):
            print(f"  Anti-flicker: stop_threshold={stop_threshold}")
        else:
            print("  Anti-flicker: failed to set stop threshold")

    return af


def get_antiflicker_info(device):
    """Print supported ranges and current Anti-flicker settings. Returns None if not available."""
    af = device.get_i_antiflicker_module()
    if af is None:
        print("Anti-flicker: not available on this device")
        return None
    print("Anti-flicker supported ranges:")
    print(f"  freq: {af.get_min_supported_frequency()}-{af.get_max_supported_frequency()} Hz")
    print(f"  duty_cycle: {af.get_min_supported_duty_cycle()}-{af.get_max_supported_duty_cycle()}%")
    print(f"  start_threshold: {af.get_min_supported_start_threshold()}-{af.get_max_supported_start_threshold()}")
    print(f"  stop_threshold: {af.get_min_supported_stop_threshold()}-{af.get_max_supported_stop_threshold()}")
    print("Current settings:")
    print(f"  enabled={af.is_enabled()}, mode={af.get_filtering_mode()}")
    print(f"  frequency_band={af.get_frequency_band()}, duty_cycle={af.get_duty_cycle()}")
    print(f"  start_threshold={af.get_start_threshold()}, stop_threshold={af.get_stop_threshold()}")
    return af


# ============================================================================
# ROI - Region of Interest (all cameras)
# ============================================================================

def setup_roi(device, enabled=None, mode=None, window=None):
    """
    Configure the Region of Interest (ROI).

    ROI limits the active pixel area. Use mode='ROI' to activate only the window,
    or mode='RONI' (Region of Non-Interest) to deactivate the window.
    set_window() is available on Gen4.1, IMX636, and GenX320.

    IMPORTANT: I_ROI.enable(True) must be called to apply ROI (per Prophesee API).
    Without it, set_mode/set_window are stored but not applied to the sensor.

    Args:
        device: HAL device object.
        enabled: If True, call roi.enable(True) to apply ROI. If False, disable.
        mode: I_ROI.Mode - ROI (activate window) or RONI (deactivate window).
        window: Tuple (x, y, width, height) defining the rectangular region.
               Use I_ROI.Window(x, y, width, height) for explicit construction.

    Returns:
        I_ROI or None if not available.
    """
    roi = device.get_i_roi()
    if roi is None:
        print("  ROI: not available on this device")
        return None

    enabled = ROI_ENABLED if enabled is None else enabled
    mode = ROI_MODE if mode is None else mode
    window = ROI_WINDOW if window is None else window

    if isinstance(mode, str):
        try:
            from metavision_hal import I_ROI
            mode = getattr(I_ROI.Mode, mode)
        except (ImportError, AttributeError) as e:
            raise ValueError(f"Invalid ROI_MODE '{mode}': {e}") from e

    if mode is not None:
        if roi.set_mode(mode):
            print(f"  ROI: mode={mode}")
        else:
            print("  ROI: failed to set mode")

    if window is not None:
        if isinstance(window, (tuple, list)) and len(window) == 4:
            try:
                from metavision_hal import I_ROI
                w = I_ROI.Window(int(window[0]), int(window[1]), int(window[2]), int(window[3]))
            except (ImportError, AttributeError) as e:
                raise RuntimeError(f"Cannot create I_ROI.Window from {window}: {e}") from e
        else:
            w = window  # assume already I_ROI.Window
        if roi.set_window(w):
            print(f"  ROI: window={window}")
        else:
            print("  ROI: failed to set window (check sensor supports set_window)")

    # Apply ROI: I_ROI.enable() must be called for settings to take effect (per Prophesee API).
    if roi.enable(enabled):
        print(f"  ROI: enabled={enabled}")
    else:
        print("  ROI: failed to enable (ensure mode and window were set first)")

    return roi


# ============================================================================
# ERC - Event Rate Control (Gen4.1, IMX636, GenX320 only)
# ============================================================================

def setup_erc(device, enabled=None, cd_event_rate=None, cd_event_count=None):
    """
    Configure the Event Rate Controller (ERC).

    ERC limits the event rate to avoid bandwidth saturation. When inactive,
    all events are transmitted (potential bandwidth limitation).
    Facility available on Gen4.1, IMX636, and GenX320 sensors only.

    Args:
        device: HAL device object.
        enabled: If True, enable ERC. If False, disable (all events pass through).
        cd_event_rate: Target event rate in events per second (alternative to cd_event_count).
        cd_event_count: Max events per count period (alternative to cd_event_rate).
                       Only one of cd_event_rate or cd_event_count should be set.

    Returns:
        I_ErcModule or None if not available.
    """
    erc = device.get_i_erc_module()
    if erc is None:
        print("  ERC: not available on this device")
        return None

    enabled = ERC_ENABLED if enabled is None else enabled
    cd_event_rate = ERC_CD_EVENT_RATE if cd_event_rate is None else cd_event_rate
    cd_event_count = ERC_CD_EVENT_COUNT if cd_event_count is None else cd_event_count

    if enabled is not None:
        if erc.enable(enabled):
            print(f"  ERC: enabled={enabled}")
        else:
            print("  ERC: failed to set enabled state")

    if cd_event_rate is not None:
        if erc.set_cd_event_rate(cd_event_rate):
            print(f"  ERC: cd_event_rate={cd_event_rate} ev/s")
        else:
            print("  ERC: failed to set cd_event_rate")

    if cd_event_count is not None:
        if erc.set_cd_event_count(cd_event_count):
            print(f"  ERC: cd_event_count={cd_event_count}")
        else:
            print("  ERC: failed to set cd_event_count")

    return erc


def get_erc_info(device):
    """Print supported ranges and current ERC settings. Returns None if not available."""
    erc = device.get_i_erc_module()
    if erc is None:
        print("ERC: not available on this device")
        return None
    print("ERC supported ranges:")
    print(f"  cd_event_rate: {erc.get_min_supported_cd_event_rate()}-{erc.get_max_supported_cd_event_rate()} ev/s")
    print(f"  cd_event_count: {erc.get_min_supported_cd_event_count()}-{erc.get_max_supported_cd_event_count()}")
    print("Current settings:")
    print(f"  enabled={erc.is_enabled()}, count_period={erc.get_count_period()} us")
    print(f"  cd_event_rate={erc.get_cd_event_rate()} ev/s, cd_event_count={erc.get_cd_event_count()}")
    return erc


# ============================================================================
# Event Trail Filter / STC / Trail (Gen4.1, IMX636, GenX320 only)
# ============================================================================

def setup_event_trail_filter(device, enabled=None, filter_type=None, threshold_us=None):
    """
    Configure the Event Trail Filter (STC / Trail) noise filter.

    Filters periodic event bursts (e.g. flicker trails). Types: TRAIL,
    STC_CUT_TRAIL, STC_KEEP_TRAIL. Facility available on Gen4.1, IMX636,
    and GenX320 sensors only.

    Args:
        device: HAL device object.
        enabled: If True, enable the filter. If False, disable.
        filter_type: I_EventTrailFilterModule.Type - TRAIL, STC_CUT_TRAIL, or STC_KEEP_TRAIL.
        threshold_us: Delay in microseconds between two bursts of events.

    Returns:
        I_EventTrailFilterModule or None if not available.
    """
    trail = device.get_i_event_trail_filter_module()
    if trail is None:
        print("  Event Trail Filter: not available on this device")
        return None

    enabled = EVENT_TRAIL_FILTER_ENABLED if enabled is None else enabled
    filter_type = EVENT_TRAIL_FILTER_TYPE if filter_type is None else filter_type
    threshold_us = EVENT_TRAIL_FILTER_THRESHOLD_US if threshold_us is None else threshold_us

    if isinstance(filter_type, str):
        try:
            from metavision_hal import I_EventTrailFilterModule
            filter_type = getattr(I_EventTrailFilterModule.Type, filter_type)
        except (ImportError, AttributeError) as e:
            raise ValueError(f"Invalid EVENT_TRAIL_FILTER_TYPE '{filter_type}': {e}") from e

    if filter_type is not None:
        if trail.set_type(filter_type):
            print(f"  Event Trail Filter: type={filter_type}")
        else:
            print("  Event Trail Filter: failed to set type")

    if threshold_us is not None:
        if trail.set_threshold(threshold_us):
            print(f"  Event Trail Filter: threshold={threshold_us} us")
        else:
            print("  Event Trail Filter: failed to set threshold")

    if enabled is not None:
        if trail.enable(enabled):
            print(f"  Event Trail Filter: enabled={enabled}")
        else:
            print("  Event Trail Filter: failed to set enabled state")

    return trail


def get_event_trail_filter_info(device):
    """Print supported ranges and current Event Trail Filter settings. Returns None if not available."""
    trail = device.get_i_event_trail_filter_module()
    if trail is None:
        print("Event Trail Filter: not available on this device")
        return None
    print("Event Trail Filter supported ranges:")
    print(f"  threshold: {trail.get_min_supported_threshold()}-{trail.get_max_supported_threshold()} us")
    print(f"  available types: {trail.get_available_types()}")
    print("Current settings:")
    print(f"  enabled={trail.is_enabled()}, type={trail.get_type()}, threshold={trail.get_threshold()} us")
    return trail


def setup_camera_with_biases(serial="", apply_custom=None, **bias_overrides):
    """
    Open a camera and optionally apply custom biases.

    This is the main convenience function. It opens the camera, applies biases
    (if enabled), and returns the device ready for use with EventsIterator.

    Args:
        serial: Camera serial number (empty = first available).
        apply_custom: Whether to apply custom biases. Defaults to APPLY_CUSTOM_BIASES.
        **bias_overrides: Optional keyword overrides for individual biases, e.g.
                          bias_diff_on=50, bias_refr=10.

    Returns:
        device: The opened and configured HAL device object.

    Example:
        from camera_biases import setup_camera_with_biases
        device = setup_camera_with_biases()
        mv_iterator = EventsIterator(device, delta_t=5000)
    """
    device = open_camera(serial)

    should_apply = apply_custom if apply_custom is not None else APPLY_CUSTOM_BIASES
    if should_apply:
        print("Applying custom camera biases...")
        apply_biases(device, **bias_overrides)
    else:
        print("Using default camera biases (APPLY_CUSTOM_BIASES = False)")

    print_biases(device)
    return device


def setup_camera_with_all_settings(
    serial="",
    apply_custom_biases=None,
    apply_antiflicker=None,
    apply_roi=None,
    apply_erc=None,
    apply_event_trail_filter=None,
    **bias_overrides,
):
    """
    Open camera and apply all configured modules in order.

    Order:
        1) Biases
        2) Anti-flicker
        3) ROI
        4) ERC
        5) Event Trail Filter

    All module-specific arguments are optional and default to top-level variables.
    """
    device = open_camera(serial)

    use_biases = APPLY_CUSTOM_BIASES if apply_custom_biases is None else apply_custom_biases
    use_antiflicker = APPLY_ANTIFLICKER if apply_antiflicker is None else apply_antiflicker
    use_roi = APPLY_ROI if apply_roi is None else apply_roi
    use_erc = APPLY_ERC if apply_erc is None else apply_erc
    use_event_trail = (
        APPLY_EVENT_TRAIL_FILTER
        if apply_event_trail_filter is None
        else apply_event_trail_filter
    )

    if use_biases:
        print("Applying custom camera biases...")
        apply_biases(device, **bias_overrides)
        print_biases(device)

    if use_antiflicker:
        print("Applying anti-flicker settings...")
        setup_antiflicker(device)

    if use_roi:
        print("Applying ROI settings...")
        setup_roi(device)

    if use_erc:
        print("Applying ERC settings...")
        setup_erc(device)

    if use_event_trail:
        print("Applying Event Trail Filter settings...")
        setup_event_trail_filter(device)

    return device
