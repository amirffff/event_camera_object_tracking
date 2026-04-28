# Copyright (c) Prophesee S.A. - All Rights Reserved
#
# Subject to Prophesee Metavision Licensing Terms and Conditions ("License T&C's").
# You may not use this file except in compliance with these License T&C's.
# A copy of these License T&C's is located in the "licensing" folder accompanying this file.

"""
Simple script to track general objects.
You can use it, for example, with the reference file traffic_monitoring.raw.

This version uses configuration variables at the top of the file instead of
command-line arguments. Modify the variables below to change the tracking parameters.
"""

import cv2
import numpy as np
import struct

from metavision_core.event_io import EventsIterator
from metavision_core.event_io import LiveReplayEventsIterator, is_live_camera
from metavision_sdk_analytics import TrackingAlgorithm, TrackingConfig, draw_tracking_results
from metavision_sdk_core import BaseFrameGenerationAlgorithm, RollingEventBufferConfig, RollingEventCDBuffer
from metavision_sdk_cv import ActivityNoiseFilterAlgorithm, TrailFilterAlgorithm
from metavision_sdk_ui import EventLoop, BaseWindow, MTWindow, UIAction, UIKeyEvent
from camera_biases import *


from camera_biases import setup_camera_with_all_settings
from aid_tools import set_high_priority, LatencyTracker
from motor_driver import Controller, MotorControl


# ============================================================================
# CONFIGURATION VARIABLES - Modify these values to change tracking parameters
# ============================================================================

# Base options
EVENT_FILE_PATH = ""  # Path to input event file (RAW or HDF5). Empty string uses camera live stream.
PROCESS_FROM = 0  # Start time to process events (in us)
PROCESS_TO = None  # End time to process events (in us). None means process until end.

# Tracker options
UPDATE_FREQUENCY = 100.0  # Tracker's update frequency, in Hz
ACCUMULATION_TIME_US = 30000  # Duration of the time slice to store in the rolling event buffer at each tracking step

# Min/Max size options (mutable dict for runtime keyboard adjustments)
SIZE_CONFIG = {"min": 10, "max": 300}  # Minimal and maximal size of an object to track (in pixels)

# Filtering options
ACTIVITY_TIME_THS = 10000  # Length of the time window for activity filtering (in us, disabled if equal to 0)
ACTIVITY_TRAIL_THS = 1000  # Length of the time window for trail filtering (in us, disabled if equal to 0)

#delta_t for the events iterator
DELTA_T = 5e3

# Outcome options
OUT_VIDEO = ""  # Path to an output AVI file to save the resulting video. Empty string disables video output.
# Latency
ENABLE_LATENCY = True
PLOT_LATENCY = True

# Replay option
REPLAY_FACTOR = 1.0  # Replay factor. If greater than 1.0 we replay with slow-motion, otherwise speed-up over real-time.

# Camera Biases
APPLY_BIASES_ON_LIVE_CAMERA = True


# Tracking configuration parameters
CAMERA_KP_PAN = 2.2
CAMERA_KI_PAN = 1
CAMERA_KD_PAN = 0
CAMERA_ACCELERATION_PAN = 2000
CAMERA_KP_TILT = 2.2
CAMERA_KI_TILT = 1
CAMERA_KD_TILT = 0
CAMERA_ACCELERATION_TILT = 2000
TRACKING_STATUS = 2 # 0: tracking off, 1: tracking on, 2: auto tracking on






#== Motor Driver setup ==
driver = Controller(host="192.168.10.86", port=4949, timeout=5.0)

if driver.connect():
    print("Connected to motor driver")
    
    # Create motor control instances for different axes
    # Axis 1
    motor1 = MotorControl(
        driver=driver,
        axis_number=1,  # First axis
        max_speed=20,
        position_units="degrees"
    )
    
    # Axis 2
    motor2 = MotorControl(
        driver=driver,
        axis_number=2,  # Second axis
        max_speed=20,
        position_units="degrees"
    )

    print("\n=== set tracking parameters ===")
    # Enable axis 1
    print("Setting camera zoom to 10")
    motor1.set_camera_zoom(1)
    print("Setting camera resolution to 1280x720")
    motor1.set_camera_resolution((1280, 720))
    print("Setting camera FOV to 41.5x23.5")
    motor1.set_camera_fov((41.5, 23.5))
    motor1.set_camera_kp(CAMERA_KP_PAN)
    motor1.set_camera_ki(CAMERA_KI_PAN)
    motor1.set_camera_kd(CAMERA_KD_PAN)
    motor1.set_camera_acceleration(CAMERA_ACCELERATION_PAN)
    motor2.set_camera_kp(CAMERA_KP_TILT)
    motor2.set_camera_ki(CAMERA_KI_TILT)
    motor2.set_camera_kd(CAMERA_KD_TILT)
    motor2.set_camera_acceleration(CAMERA_ACCELERATION_TILT)
    motor1.set_tracking_status(TRACKING_STATUS)

def main():
    """Main"""

    # --- latency tracker -----------------------------------------------------
    latency_tracker = LatencyTracker(plot_on_exit=PLOT_LATENCY) if ENABLE_LATENCY else None

    if PROCESS_TO is not None and PROCESS_FROM > PROCESS_TO:
        print(f"The processing time interval is not valid. [{PROCESS_FROM}, {PROCESS_TO}]")
        exit(1)

    # [GENERIC_TRACKING_CREATE_ROLLING_BUFFER_BEGIN]
    # Rolling event buffer
    buffer_config = RollingEventBufferConfig.make_n_us(ACCUMULATION_TIME_US)
    rolling_buffer = RollingEventCDBuffer(buffer_config)
    # [GENERIC_TRACKING_CREATE_ROLLING_BUFFER_END]

    # [GENERIC_TRACKING_CREATE_ITERATOR_BEGIN]
    # Events iterator on Camera or event file
        # Open camera with configured biases
    device = None
    if APPLY_BIASES_ON_LIVE_CAMERA and EVENT_FILE_PATH == "":
        # Open camera with configured biases, then pass the device to EventsIterator
        device = setup_camera_with_all_settings()
        mv_iterator = EventsIterator(
        input_path=device,
        start_ts=PROCESS_FROM,
        max_duration=PROCESS_TO - PROCESS_FROM if PROCESS_TO else None,
        delta_t=DELTA_T)
    else:
        mv_iterator = EventsIterator(
        input_path=EVENT_FILE_PATH, 
        start_ts=PROCESS_FROM,
        max_duration=PROCESS_TO - PROCESS_FROM if PROCESS_TO else None,
        delta_t=DELTA_T)
    # --- events iterator -----------------------------------------------------
    if REPLAY_FACTOR > 0 and not is_live_camera(EVENT_FILE_PATH):
        mv_iterator = LiveReplayEventsIterator(mv_iterator, replay_factor=REPLAY_FACTOR)
    height, width = mv_iterator.get_size()  # Camera Geometry

    # Noise + Trail filter that will be applied to events
    activity_noise_filter = ActivityNoiseFilterAlgorithm(width, height, ACTIVITY_TIME_THS)
    trail_filter = TrailFilterAlgorithm(width, height, ACTIVITY_TRAIL_THS)

    # Tracking Algorithm
    tracking_config = TrackingConfig()  # Default configuration
    tracking_algo = TrackingAlgorithm(sensor_width=width, sensor_height=height, tracking_config=tracking_config)
    tracking_algo.min_size = SIZE_CONFIG["min"]
    tracking_algo.max_size = SIZE_CONFIG["max"]

    output_img = np.zeros((height, width, 3), np.uint8)

    events_buf = ActivityNoiseFilterAlgorithm.get_empty_output_buffer()
    tracking_results = tracking_algo.get_empty_output_buffer()

    # [GENERIC_TRACKING_MAIN_PROCESSING_BEGIN]
    def process_tracking(evs):
        if latency_tracker:
            latency_tracker.start_iteration()
        if len(evs) != 0:
            rolling_buffer.insert_events(evs)
            tracking_algo.process_events(rolling_buffer, tracking_results)
            tracking_results_data = tracking_results.numpy()
            if tracking_results_data.shape[0] > 0:
                obj = tracking_results_data[0]
                obj_id = int(obj['object_id_'])
                x = float(obj['x'])
                y = float(obj['y'])
                width = float(obj['width_'])
                height = float(obj['height_'])
                timestamp = float(obj['t'])
                x1 = x - width / 2
                y1 = y - height / 2
                x2 = x + width / 2
                y2 = y + height / 2
                #print(f"ID={obj_id}, x={x:.1f}, y={y:.1f}, width={width:.1f}, height={height:.1f}, timestamp={timestamp:.1f}")
                #motor1.stream_data_pixels(target_id=obj_id, classification=0, confidance=0, x1=x1, y1=y1, x2=x2, y2=y2)

                x1_bytes = list(struct.pack('>h', int(x1)))
                y1_bytes = list(struct.pack('>h', int(y1)))
                x2_bytes = list(struct.pack('>h', int(x2)))
                y2_bytes = list(struct.pack('>h', int(y2)))

                packet = [
                    0x50, 0x54,           # Header
                    0x0F,                 # Length (data portion after header)
                    0x00,                 # Group ID
                    0x00,                 # Axis number
                    0x0A, # Command type
                    0x1C, # Command type
                    0x00,                 # target_id
                    0x00,                 # classification
                    0x00,                 # confidance
                ]
                packet.extend(x1_bytes)
                packet.extend(y1_bytes)
                packet.extend(x2_bytes)
                packet.extend(y2_bytes)
                checksum = sum(packet[2:]) % 256
                packet.append(checksum)
                driver.socket.sendall(bytes(packet))
                center_x = output_img.shape[1] // 2
                center_y = output_img.shape[0] // 2
                error_center_x = center_x - x
                error_center_y = center_y - y
                #print(f"Error center x: {error_center_x}, Error center y: {error_center_y}")
                '''
                for obj in tracking_results_data:
                    if obj['object_id_'] != 0:
                        continue
                    obj_id = int(obj['object_id_'])
                    x = float(obj['x'])
                    y = float(obj['y'])
                    width = float(obj['width_'])
                    height = float(obj['height_'])
                    timestamp = float(obj['t'])
                    x1 = x - width / 2
                    y1 = y - height / 2
                    x2 = x + width / 2
                    y2 = y + height / 2
                    print(f"ID={obj_id}, x={x:.1f}, y={y:.1f}, width={width:.1f}, height={height:.1f}, timestamp={timestamp:.1f}")
                    #motor1.stream_data_pixels(target_id=obj_id, classification=0, confidance=0, x1=x1, y1=y1, x2=x2, y2=y2)

                    x1_bytes = list(struct.pack('>h', int(x1)))
                    y1_bytes = list(struct.pack('>h', int(y1)))
                    x2_bytes = list(struct.pack('>h', int(x2)))
                    y2_bytes = list(struct.pack('>h', int(y2)))

                    packet = [
                        0x50, 0x54,           # Header
                        0x0F,                 # Length (data portion after header)
                        0x00,                 # Group ID
                        0x00,                 # Axis number
                        0x0A, # Command type
                        0x1C, # Command type
                        0x00,                 # target_id
                        0x00,                 # classification
                        0x00,                 # confidance
                    ]
                    packet.extend(x1_bytes)
                    packet.extend(y1_bytes)
                    packet.extend(x2_bytes)
                    packet.extend(y2_bytes)
                    checksum = sum(packet[2:]) % 256
                    packet.append(checksum)
                    driver.socket.sendall(bytes(packet))
                ''' #end of the for loop commented code
            else:
                #print("No objects found")
                pass
            BaseFrameGenerationAlgorithm.generate_frame(rolling_buffer, output_img)
            draw_tracking_results(evs['t'][-1], tracking_results, output_img)

        # Draw a red cross at the center of the window
        center_x = output_img.shape[1] // 2
        center_y = output_img.shape[0] // 2
        cv2.drawMarker(output_img, (center_x, center_y), color=(0, 0, 255), markerType=cv2.MARKER_CROSS, 
                       markerSize=30, thickness=2, line_type=cv2.LINE_AA)
        window.show_async(output_img)
        if OUT_VIDEO:
            video_writer.write(output_img)
        if latency_tracker:
            latency_tracker.end_iteration()
    # [GENERIC_TRACKING_MAIN_PROCESSING_END]

    # Window - Graphical User Interface (Display tracking results and process keyboard events)
    with MTWindow(title="Generic Tracking", width=width, height=height, mode=BaseWindow.RenderMode.BGR) as window:
        window.show_async(output_img)

        if OUT_VIDEO:
            fourcc = cv2.VideoWriter_fourcc('M', 'J', 'P', 'G')
            video_name = OUT_VIDEO + ".avi"
            video_writer = cv2.VideoWriter(video_name, fourcc, 20, (width, height))

        def keyboard_cb(key, scancode, action, mods):
            SIZE_STEP = 0.1

            if action != UIAction.RELEASE:
                return
            if key == UIKeyEvent.KEY_ESCAPE or key == UIKeyEvent.KEY_Q:
                window.set_close_flag()
            # A: Increase kp value of pan axis of the tracking algorithm
            elif key == UIKeyEvent.KEY_A:
                motor1.get_camera_kp()
                kp_pan = motor1.get_camera_kp()
                motor1.set_camera_kp(kp_pan + SIZE_STEP)
            # B: Decrease kp value of pan axis of the tracking algorithm
            elif key == UIKeyEvent.KEY_Z:
                motor1.get_camera_kp()
                kp_pan = motor1.get_camera_kp()
                if kp_pan - SIZE_STEP < 0:
                    print("Kp value cannot be less than 0")
                    return
                motor1.set_camera_kp(kp_pan - SIZE_STEP)
            # C: Increase kp value of tilt axis of the tracking algorithm
            elif key == UIKeyEvent.KEY_S:
                motor2.get_camera_kp()
                kp_tilt = motor2.get_camera_kp()
                motor2.set_camera_kp(kp_tilt + SIZE_STEP)
            # D: Decrease kp value of tilt axis of the tracking algorithm
            elif key == UIKeyEvent.KEY_X:
                motor2.get_camera_kp()
                camera_kp_new = motor2.get_camera_kp() - SIZE_STEP
                print(f"Camera kp new: {camera_kp_new}")
                if camera_kp_new < 0:
                    camera_kp_new = 0
                    print("Kp value cannot be less than 0")
                    return
                motor2.set_camera_kp(camera_kp_new) 
            # E: Increase ki value of pan axis of the tracking algorithm
            elif key == UIKeyEvent.KEY_D:
                motor1.get_camera_ki()
                camera_ki_new = motor1.get_camera_ki() + SIZE_STEP
                motor1.set_camera_ki(camera_ki_new)
            # F: Decrease ki value of pan axis of the tracking algorithm
            elif key == UIKeyEvent.KEY_C:
                motor1.get_camera_ki()
                camera_ki_new = motor1.get_camera_ki() - SIZE_STEP
                print(f"Camera ki new: {camera_ki_new}")
                if camera_ki_new < 0:
                    camera_ki_new = 0
                    print("Ki value cannot be less than 0")
                    return
                motor1.set_camera_ki(camera_ki_new)
            # G: Increase ki value of tilt axis of the tracking algorithm
            elif key == UIKeyEvent.KEY_F:
                motor2.get_camera_ki()
                camera_ki_new = motor2.get_camera_ki() + SIZE_STEP
                motor2.set_camera_ki(camera_ki_new)
            # H: Decrease ki value of tilt axis of the tracking algorithm
            elif key == UIKeyEvent.KEY_V:
                motor2.get_camera_ki()
                camera_ki_new = motor2.get_camera_ki() - SIZE_STEP
                print(f"Camera ki new: {camera_ki_new}")
                if camera_ki_new < 0:
                    camera_ki_new = 0
                    print("Ki value cannot be less than 0")
                    return
                motor2.set_camera_ki(camera_ki_new)
            # I: Increase kd value of pan axis of the tracking algorithm
            elif key == UIKeyEvent.KEY_G:
                motor1.get_camera_kd()
                camera_kd_new = motor1.get_camera_kd() + SIZE_STEP
                motor1.set_camera_kd(camera_kd_new)
            # J: Decrease kd value of pan axis of the tracking algorithm
            elif key == UIKeyEvent.KEY_B:
                motor1.get_camera_kd()
                camera_kd_new = motor1.get_camera_kd() - SIZE_STEP
                print(f"Camera kd new: {camera_kd_new}")
                if camera_kd_new < 0:
                    camera_kd_new = 0
                    print("Kd value cannot be less than 0")
                    return
                motor1.set_camera_kd(camera_kd_new)
            # K: Increase kd value of tilt axis of the tracking algorithm
            elif key == UIKeyEvent.KEY_H:
                motor2.get_camera_kd()
                camera_kd_new = motor2.get_camera_kd() + SIZE_STEP
                motor2.set_camera_kd(camera_kd_new)
            # L: Decrease kd value of tilt axis of the tracking algorithm
            elif key == UIKeyEvent.KEY_N:
                motor2.get_camera_kd()
                camera_kd_new = motor2.get_camera_kd() - SIZE_STEP
                print(f"Camera kd new: {camera_kd_new}")
                if camera_kd_new < 0:
                    camera_kd_new = 0
                    print("Kd value cannot be less than 0")
                    return
                motor2.set_camera_kd(camera_kd_new)
            # M: Increase acceleration value of pan axis of the tracking algorithm
            elif key == UIKeyEvent.KEY_J:
                motor1.get_camera_acceleration()
                camera_acceleration_new = motor1.get_camera_acceleration() + SIZE_STEP
                motor1.set_camera_acceleration(camera_acceleration_new)
            # N: Decrease acceleration value of pan axis of the tracking algorithm
            elif key == UIKeyEvent.KEY_M:
                motor1.get_camera_acceleration()
                camera_acceleration_new = motor1.get_camera_acceleration() - SIZE_STEP
                print(f"Camera acceleration new: {camera_acceleration_new}")
                if camera_acceleration_new < 0:
                    camera_acceleration_new = 0
                    print("Acceleration value cannot be less than 0")
                    return
                motor1.set_camera_acceleration(camera_acceleration_new)
            # O: Increase acceleration value of tilt axis of the tracking algorithm
            elif key == UIKeyEvent.KEY_I:
                motor2.get_camera_acceleration()
                camera_acceleration_new = motor2.get_camera_acceleration() + SIZE_STEP
                print(f"Camera acceleration new: {camera_acceleration_new}")
                if camera_acceleration_new < 0:
                    camera_acceleration_new = 0
                    print("Acceleration value cannot be less than 0")
                    return
                motor2.set_camera_acceleration(camera_acceleration_new)
            # P: Decrease acceleration value of tilt axis of the tracking algorithm
            elif key == UIKeyEvent.KEY_K:
                motor2.get_camera_acceleration()
                camera_acceleration_new = motor2.get_camera_acceleration() - SIZE_STEP
                print(f"Camera acceleration new: {camera_acceleration_new}")
                if camera_acceleration_new < 0:
                    camera_acceleration_new = 0
                    print("Acceleration value cannot be less than 0")
                    return
                motor2.set_camera_acceleration(camera_acceleration_new)
        window.set_keyboard_callback(keyboard_cb)
        print("Press 'q' to leave the program.\n"
              "Press 'a' to increase the kp value of the pan axis of the tracking algorithm.\n"
              "Press 'z' to decrease the kp value of the pan axis of the tracking algorithm.\n" 
              "Press 's' to increase the kp value of the tilt axis of the tracking algorithm.\n"
              "Press 'x' to decrease the kp value of the tilt axis of the tracking algorithm.\n"
              "Press 'd' to increase the ki value of the pan axis of the tracking algorithm.\n"
              "Press 'c' to decrease the ki value of the pan axis of the tracking algorithm.\n"
              "Press 'f' to increase the ki value of the tilt axis of the tracking algorithm.\n"
              "Press 'v' to decrease the ki value of the tilt axis of the tracking algorithm.\n"
              "Press 'g' to increase the kd value of the pan axis of the tracking algorithm.\n"
              "Press 'b' to increase the kd value of the pan axis of the tracking algorithm.\n"
              "Press 'h' to decrease the kd value of the pan axis of the tracking algorithm.\n"
              "Press 'n' to increase the kd value of the tilt axis of the tracking algorithm.\n"
              "Press 'j' to decrease the ki value of the pan axis of the tracking algorithm.\n"
              "Press 'm' to decrease the acceleration value of the pan axis of the tracking algorithm.\n"
              "Press 'i' to increase the acceleration value of the tilt axis of the tracking algorithm.\n"
              "Press 'k' to decrease the acceleration value of the tilt axis of the tracking algorithm.")

        # [GENERIC_TRACKING_MAIN_LOOP_BEGIN]
        # Process events
        for evs in mv_iterator:
            # Dispatch system events to the window
            EventLoop.poll_and_dispatch()

            # Process events
            if ACTIVITY_TIME_THS > 0:
                activity_noise_filter.process_events(evs, events_buf)
                if ACTIVITY_TRAIL_THS > 0:
                    trail_filter.process_events_(events_buf)

                process_tracking(events_buf.numpy())

            elif ACTIVITY_TRAIL_THS > 0:
                trail_filter.process_events(evs, events_buf)

                process_tracking(events_buf.numpy())
            else:
                process_tracking(evs)

            if window.should_close():
                break
        # [GENERIC_TRACKING_MAIN_LOOP_END]

        if OUT_VIDEO:
            video_writer.release()
            print("Video has been saved in " + video_name)

        if latency_tracker:
            latency_tracker.print_report()
            if latency_tracker.plot_on_exit:
                latency_tracker.plot_results()

if __name__ == "__main__":
    main()
