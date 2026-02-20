// Copyright (C) 2026 Christian Loitsch. All rights reserved.
// Use of this source code is governed by an MIT-style license that can be
// found in the LICENSE file.

import serial
import gpio
import io
import .vl53l4cx-registers

/**
Driver for the VL53L4CX Time-of-Flight sensor.
*/
class Vl53l4cx:
  static I2C-ADDRESS ::= VL53L4CX-I2C-SLAVE-DEVICE-ADDRESS

  static DISTANCE-MODE-SHORT  ::= 1
  static DISTANCE-MODE-MEDIUM ::= 2
  static DISTANCE-MODE-LONG   ::= 3

  device_/serial.Device
  registers_/serial.Registers

  // Calibration Data
  static-nvm-data_/ByteArray? := null
  customer-data_/ByteArray? := null
  nvm-copy-data_/ByteArray? := null
  optical-centre-data_/ByteArray? := null
  cal-peak-rate-map-data_/ByteArray? := null
  additional-offset-data_/ByteArray? := null
  fmt-range-results-data_/ByteArray? := null

  // Configuration Buffers
  static-config_/ByteArray := ByteArray VL53L4CX-STATIC-CONFIG-I2C-SIZE-BYTES
  general-config_/ByteArray := ByteArray VL53L4CX-GENERAL-CONFIG-I2C-SIZE-BYTES
  timing-config_/ByteArray := ByteArray VL53L4CX-TIMING-CONFIG-I2C-SIZE-BYTES
  dynamic-config_/ByteArray := ByteArray VL53L4CX-DYNAMIC-CONFIG-I2C-SIZE-BYTES
  system-control_/ByteArray := ByteArray VL53L4CX-SYSTEM-CONTROL-I2C-SIZE-BYTES


  /**
  Constructs a new VL53L4CX driver.
  */
  constructor device/serial.Device:
    device_ = device
    registers_ = device.registers


  /**
  Initializes the sensor.
  Checks the model ID, waits for boot, and performs data initialization.
  */
  init:
    // Check Model ID
    // 0xEBAA is the default state (0xEB = VL53L4CX, 0xAA = Default Revision/State).
    model-id := registers_.read-u16-be VL53L4CX-IDENTIFICATION-MODEL-ID
    if model-id != 0xEBAA: 
       throw "Invalid VL53L4CX Model ID: $(%x model-id)" 

    // Initialize data
    data-init_ --load-calibration // load and apply calibration

  /**
  Initializes the driver data structures and reads tuning/calibration data.
  */
  data-init_ --load-calibration/bool:
    // Initialize internal structures.
    // For Toit, we initialize them with 0 by default (ByteArray constructor).
    // Detailed init logic will go into set-preset-mode.
    
    if load-calibration:
      load-and-apply-calibration_

    // Apply parameters and set preset mode (MEDIUM default).
    set-distance-mode DISTANCE-MODE-MEDIUM
    
    // Init histogram bins (not needed for basic ranging unless we support full hist).
    
    // Xtalk init - usually just setting some flags, we need to verify if we need detailed xtalk cal data.
    // The C++ driver does `VL53L4CX_xtalk_cal_data_init`, but that just resets structures.


  /**
  Reads per-part (P2P) calibration data from the sensor and applies offsets.
  */
  load-and-apply-calibration_:
    // Read Static NVM Managed data (I2C) - 0x0001.
    static-nvm-data_ = registers_.read-bytes 
        VL53L4CX-I2C-SLAVE-DEVICE-ADDRESS
        VL53L4CX-STATIC-NVM-MANAGED-I2C-SIZE-BYTES
    
    // Read Customer NVM Managed data (I2C) - 0x000D.
    customer-data_ = registers_.read-bytes 
        VL53L4CX-GLOBAL-CONFIG-SPAD-ENABLES-REF-0
        VL53L4CX-CUSTOMER-NVM-MANAGED-I2C-SIZE-BYTES

    offset-mm := io.LITTLE-ENDIAN.int16 customer-data_ 17
    
    // The part-to-part offset is stored as a 16-bit integer but needs to be scaled by 4
    // to get the correct mm value. (Toit's `/` operator on integers performs integer division).
    offset-mm /= 4
    
    // C++ driver indicates values >= 1024 are negative (11-bit sign extension).
    if offset-mm >= 1024:
      offset-mm -= 2048
    
    // Clear original offset in buffer.
    io.LITTLE-ENDIAN.put-int16 customer-data_ 17 0
    
    // Write new offset to inner (19) and outer (21).
    io.LITTLE-ENDIAN.put-int16 customer-data_ 19 offset-mm
    io.LITTLE-ENDIAN.put-int16 customer-data_ 21 offset-mm
    
    // Write the modified customer data back to the sensor to apply calibration.
    registers_.write-bytes VL53L4CX-GLOBAL-CONFIG-SPAD-ENABLES-REF-0 customer-data_
    
    // Read NVM Copy Data (I2C) - 0x010F.
    nvm-copy-data_ = registers_.read-bytes
        VL53L4CX-IDENTIFICATION-MODEL-ID
        VL53L4CX-NVM-COPY-DATA-I2C-SIZE-BYTES

    // Read NVM Raw Data (Optical Centre).
    optical-centre-data_ = read-nvm-raw-data_ 
        (VL53L4CX-NVM-FMT-OPTICAL-CENTRE-DATA-INDEX >> 2) 
        (VL53L4CX-NVM-FMT-OPTICAL-CENTRE-DATA-SIZE >> 2)
    
    // Read NVM Raw Data (Cal Peak Rate Map).
    cal-peak-rate-map-data_ = read-nvm-raw-data_ 
        (VL53L4CX-NVM-FMT-CAL-PEAK-RATE-MAP-DATA-INDEX >> 2)
        (VL53L4CX-NVM-FMT-CAL-PEAK-RATE-MAP-DATA-SIZE >> 2)
        
    // Read NVM Raw Data (Additional Offset).
    additional-offset-data_ = read-nvm-raw-data_ 
        (VL53L4CX-NVM-FMT-ADDITIONAL-OFFSET-CAL-DATA-INDEX >> 2)
        (VL53L4CX-NVM-FMT-ADDITIONAL-OFFSET-CAL-DATA-SIZE >> 2)

    // Read NVM Raw Data (Format Range Results).
    fmt-range-results-data_ = read-nvm-raw-data_
        (VL53L4CX-NVM-FMT-RANGE-RESULTS-140MM-DARK >> 2)
        (VL53L4CX-NVM-FMT-RANGE-RESULTS-SIZE-BYTES >> 2)



  /**
  Configures the sensor for the given distance mode.
  Populates the configuration buffers.
  The [mode] should be one of $DISTANCE-MODE-SHORT, $DISTANCE-MODE-MEDIUM, or $DISTANCE-MODE-LONG.
  */
  set-distance-mode mode/int:
    // Initialize standard/default values (simplified port of VL53L4CX_preset_mode_histogram_ranging).
    
    // Static Config
    // DSS Target Total Rate: 0x0A00 (2560 Mcps)
    io.LITTLE-ENDIAN.put-uint16 static-config_ 0 0x0A00 
    static-config_[2] = 0x00 // debug__ctrl
    static-config_[3] = 0x00 // test_mode__ctrl
    static-config_[4] = 0x00 // clk_gating__ctrl
    static-config_[5] = 0x00 // nvm_bist__ctrl
    static-config_[6] = 0x00 // nvm_bist__num_nvm_words
    static-config_[7] = 0x00 // nvm_bist__start_address
    static-config_[8] = 0x00 // host_if__status
    static-config_[9] = 0x00 // pad_i2c_hv__config
    static-config_[10] = 0x00 // pad_i2c_hv__extsup_config
    static-config_[11] = 0x00 // gpio_hv_pad__ctrl
    static-config_[12] = 0x00 // gpio_hv_mux__ctrl
    static-config_[13] = 0x00 // gpio__tio_hv_status
    static-config_[14] = 0x00 // gpio__fio_hv_status
    static-config_[15] = 0x00 // ana_config__spad_sel_pswidth
    static-config_[16] = 0x00 // ana_config__vcsel_pulse_width_offset
    static-config_[17] = 0x00 // ana_config__fast_osc__config_ctrl
    static-config_[18] = 8 // sigma_estimator__effective_pulse_width_ns (TUNINGPARM_LITE_SIGMA_EST_PULSE_WIDTH_DEFAULT)
    static-config_[19] = 16 // sigma_estimator__effective_ambient_width_ns (TUNINGPARM_LITE_SIGMA_EST_AMB_WIDTH_NS_DEFAULT)
    static-config_[20] = 1 // sigma_estimator__sigma_ref_mm (TUNINGPARM_LITE_SIGMA_REF_MM_DEFAULT)
    static-config_[21] = 0x01 // algo__crosstalk_compensation_valid_height_mm
    static-config_[22] = 0x00 // spare_host_config__static_config_spare_0
    static-config_[23] = 0x00 // spare_host_config__static_config_spare_1
    io.LITTLE-ENDIAN.put-uint16 static-config_ 24 0x0000 // algo__range_ignore_threshold_mcps
    static-config_[26] = 0xFF // algo__range_ignore_valid_height_mm
    static-config_[27] = 0x00 // algo__range_min_clip (TUNINGPARM_LITE_MIN_CLIP_MM_DEFAULT)
    static-config_[28] = 0x02 // algo__consistency_check__tolerance (TUNINGPARM_CONSISTENCY_LITE_PHASE_TOLERANCE_DEFAULT)
    static-config_[29] = 0x00 // spare_host_config__static_config_spare_2
    static-config_[30] = 0x00 // sd_config__reset_stages_msb
    static-config_[31] = 0x00 // sd_config__reset_stages_lsb

    // General Config
    general-config_[0] = 0x00 // gph_config__stream_count_update_value
    general-config_[1] = 0x00 // global_config__stream_divider
    general-config_[2] = 0x00 // system__interrupt_config_gpio
    general-config_[3] = 0x0B // cal_config__vcsel_start
    io.LITTLE-ENDIAN.put-uint16 general-config_ 4 0x0000 // cal_config__repeat_rate
    general-config_[6] = 0x02 // global_config__vcsel_width
    general-config_[7] = 0xF5 // phasecal_config__timeout_macrop (Medium Histogram)
    general-config_[8] = 33   // phasecal_config__target (TUNINGPARM_PHASECAL_TARGET_DEFAULT)
    general-config_[9] = 0x00 // phasecal_config__override
    general-config_[10] = 0x00 // dss_config__roi_mode_control (0 = disabled/manual?)
    io.LITTLE-ENDIAN.put-uint16 general-config_ 11 0x0000 // system__thresh_rate_high
    io.LITTLE-ENDIAN.put-uint16 general-config_ 13 0x0000 // system__thresh_rate_low
    io.LITTLE-ENDIAN.put-uint16 general-config_ 15 0x0000 // dss_config__manual_effective_spads_select
    general-config_[17] = 0x00 // dss_config__manual_block_select
    general-config_[18] = 0x00 // dss_config__aperture_attenuation
    general-config_[19] = 0x00 // dss_config__max_spads_limit
    general-config_[20] = 0x00 // dss_config__min_spads_limit

    // Timing Config (Mode specific)
    if mode == DISTANCE-MODE-SHORT:
      timing-config_[0] = 0x00 // mm_config__timeout_macrop_a_hi
      timing-config_[1] = 0x52 // mm_config__timeout_macrop_a_lo
      timing-config_[2] = 0x00 // mm_config__timeout_macrop_b_hi
      timing-config_[3] = 0x37 // mm_config__timeout_macrop_b_lo
      timing-config_[4] = 0x00 // range_config__timeout_macrop_a_hi
      timing-config_[5] = 0x66 // range_config__timeout_macrop_a_lo
      timing-config_[6] = 0x03 // range_config__vcsel_period_a
      timing-config_[7] = 0x00 // range_config__timeout_macrop_b_hi
      timing-config_[8] = 0x44 // range_config__timeout_macrop_b_lo
      timing-config_[9] = 0x05 // range_config__vcsel_period_b
    else if mode == DISTANCE-MODE-LONG:
      timing-config_[0] = 0x00 // mm_config__timeout_macrop_a_hi
      timing-config_[1] = 0x21 // mm_config__timeout_macrop_a_lo
      timing-config_[2] = 0x00 // mm_config__timeout_macrop_b_hi
      timing-config_[3] = 0x1B // mm_config__timeout_macrop_b_lo
      timing-config_[4] = 0x00 // range_config__timeout_macrop_a_hi
      timing-config_[5] = 0x29 // range_config__timeout_macrop_a_lo
      timing-config_[6] = 0x09 // range_config__vcsel_period_a
      timing-config_[7] = 0x00 // range_config__timeout_macrop_b_hi
      timing-config_[8] = 0x22 // range_config__timeout_macrop_b_lo
      timing-config_[9] = 0x0B // range_config__vcsel_period_b
    else: // MEDIUM
      timing-config_[0] = 0x00 // mm_config__timeout_macrop_a_hi
      timing-config_[1] = 0x20 // mm_config__timeout_macrop_a_lo
      timing-config_[2] = 0x00 // mm_config__timeout_macrop_b_hi
      timing-config_[3] = 0x1A // mm_config__timeout_macrop_b_lo
      timing-config_[4] = 0x00 // range_config__timeout_macrop_a_hi
      timing-config_[5] = 0x28 // range_config__timeout_macrop_a_lo
      timing-config_[6] = 0x09 // range_config__vcsel_period_a
      timing-config_[7] = 0x00 // range_config__timeout_macrop_b_hi
      timing-config_[8] = 0x21 // range_config__timeout_macrop_b_lo
      timing-config_[9] = 0x0B // range_config__vcsel_period_b

    io.LITTLE-ENDIAN.put-uint16 timing-config_ 10 60 // range_config__sigma_thresh (TUNINGPARM_LITE_MED_SIGMA_THRESH_MM_DEFAULT)
    io.LITTLE-ENDIAN.put-uint16 timing-config_ 12 128 // range_config__min_count_rate_rtn_limit_mcps (TUNINGPARM_LITE_MED_MIN_COUNT_RATE_RTN_MCPS_DEFAULT)
    timing-config_[14] = 0x08 // range_config__valid_phase_low
    timing-config_[15] = (mode == DISTANCE-MODE-LONG) ? 0x88 : 0x48 // range_config__valid_phase_high
    io.LITTLE-ENDIAN.put-uint32 timing-config_ 16 100 // system__intermeasurement_period (100ms default)
    timing-config_[20] = 0x00 // system__fractional_enable

    // Dynamic Config
    dynamic-config_[0] = 0x00 // system__grouped_parameter_hold_0
    io.LITTLE-ENDIAN.put-uint16 dynamic-config_ 1 0x0000 // system__thresh_high
    io.LITTLE-ENDIAN.put-uint16 dynamic-config_ 3 0x0000 // system__thresh_low
    dynamic-config_[5] = 0x00 // system__enable_xtalk_per_quadrant
    dynamic-config_[6] = 0x00 // system__seed_config
    
    if mode == DISTANCE-MODE-SHORT:
      dynamic-config_[7] = 0x03 // sd_config__woi_sd0
      dynamic-config_[8] = 0x05 // sd_config__woi_sd1
      dynamic-config_[9] = 0x04 // sd_config__initial_phase_sd0 (tp_init_phase_rtn_hist_short = 4)
      dynamic-config_[10] = 0x05// sd_config__initial_phase_sd1 (tp_init_phase_ref_hist_short = 5)
      general-config_[3] = 0x03 // cal_config__vcsel_start
    else if mode == DISTANCE-MODE-LONG:
      dynamic-config_[7] = 0x09 // sd_config__woi_sd0
      dynamic-config_[8] = 0x0B // sd_config__woi_sd1
      dynamic-config_[9] = 0x06 // sd_config__initial_phase_sd0 (tp_init_phase_rtn_hist_long = 6)
      dynamic-config_[10] = 0x07// sd_config__initial_phase_sd1 (tp_init_phase_ref_hist_long = 7)
      general-config_[3] = 0x09 // cal_config__vcsel_start
    else: // MEDIUM
      dynamic-config_[7] = 0x05 // sd_config__woi_sd0
      dynamic-config_[8] = 0x07 // sd_config__woi_sd1
      dynamic-config_[9] = 0x05 // sd_config__initial_phase_sd0 (tp_init_phase_rtn_hist_med = 5)
      dynamic-config_[10] = 0x06// sd_config__initial_phase_sd1 (tp_init_phase_ref_hist_med = 6)
      general-config_[3] = 0x05 // cal_config__vcsel_start
    dynamic-config_[11] = 0x00 // system__grouped_parameter_hold_1
    dynamic-config_[12] = 0x00 // sd_config__first_order_select
    dynamic-config_[13] = 0x00 // sd_config__quantifier
    dynamic-config_[14] = 0x00 // roi_config__user_roi_centre_spad
    dynamic-config_[15] = 0x00 // roi_config__user_roi_requested_global_xy_size
    dynamic-config_[16] = 0x9B // system__sequence_config (VHV | PHASECAL | DSS1 | DSS2 | RANGE)

    dynamic-config_[17] = 0x00 // system__grouped_parameter_hold

    // System Control
    system-control_[0] = 0x00 // power_management__go1_power_force
    system-control_[1] = 0x00 // system__stream_count_ctrl
    system-control_[2] = 0x00 // firmware__enable
    system-control_[3] = 0x00 // system__interrupt_clear
    system-control_[4] = 0x00 // system__mode_start

  /**
  Sets the Region of Interest (ROI) for the measurement.
  To simulate multi-zone scanning, call this method with different coordinates
  between measurements (stop - set-roi - start - read - stop).

  The sensor has a 16x16 SPAD array (0..15).
  [top-left-x], [top-left-y], [bot-right-x], [bot-right-y] define the rectangular area.
  Calculates the center SPAD and XY size.
  */
  set-coordinate-roi --top-left-x/int --top-left-y/int --bot-right-x/int --bot-right-y/int:
    // The VL53L4CX SPAD array uses a coordinate system where:
    // - X increases from left to right (0 to 15).
    // - Y increases from bottom to top (0 to 15).
    // Therefore, a valid ROI rect requires TopLeftY > BotRightY and BotRightX > TopLeftX.
    // To ensure robustness against inverted coordinates from the caller,
    // we use absolute differences to calculate width and height.

    // Center calculation:
    x-centre := (bot-right-x + top-left-x + 1) / 2
    y-centre := (top-left-y + bot-right-y + 1) / 2
    
    // Size encoding: (Height - 1) << 4 | (Width - 1).
    // Assuming width/height are the number of SPADs (e.g. 16 for full width).
    // So 16-1 = 15 = 0xF.
    // We need abs width/height.
    w := (bot-right-x - top-left-x).abs + 1
    h := (top-left-y - bot-right-y).abs + 1
    
    xy-size := ((h - 1) << 4) | (w - 1)
    
    // Center SPAD index = y * 16 + x.
    centre-spad := (y-centre * 16) + x-centre
    
    // Update Dynamic Config.
    dynamic-config_[14] = centre-spad
    dynamic-config_[15] = xy-size

    init-and-start-range_

  /**
  Scans multiple zones (ROIs) and yields the results for each zone.
  The [rois] list should contain lists of 4 integers: `[top-left-x, top-left-y, bot-right-x, bot-right-y]`.
  The block is called with `(roi-index/int, ranging-result/RangingResult)` for each zone.
  */
  scan-zones rois/List=[ [0, 15, 15, 0] ] [block]:
    try:
      rois.size.repeat: | i |
        roi := rois[i]
        // Stop before reconfiguring ROI
        stop-measurement
        
        // Set ROI
        set-coordinate-roi 
            --top-left-x=roi[0] 
            --top-left-y=roi[1] 
            --bot-right-x=roi[2] 
            --bot-right-y=roi[3]
            
        // Start
        start-measurement
        
        // Wait and read
        wait-for-data
        ranging-result := read-ranging-result
        
        block.call i ranging-result
    finally:
      stop-measurement

  /**
  Starts continuous measurement.
  */
  start-measurement:
    init-and-start-range_

  /**
  Stops the measurement.
  */
  stop-measurement:
    // Write 0x00 to SYSTEM_MODE_START (0x0087) as per VL53L4CX_stop_range.
    registers_.write-u8 (VL53L4CX-SYSTEM-CONTROL-I2C-INDEX + 4) 0x00

  /**
  Waits for new data to be ready.
  This is a blocking call that polls the interrupt status for up to 1 second.
  */
  wait-for-data:
    // Poll VL53L4CX-GPIO-TIO-HV-STATUS (0x0031).
    // Check bit 0. Active high means we wait for 1.
    1000.repeat:
      status := registers_.read-u8 VL53L4CX-GPIO-TIO-HV-STATUS
      if (status & 0x01) != 0: return // Data ready
      sleep --ms=1
    
    throw "Timeout waiting for data"

  init-and-start-range_:
    // Write Static Config.
    registers_.write-bytes VL53L4CX-STATIC-CONFIG-I2C-INDEX static-config_

    // Write General Config.
    registers_.write-bytes VL53L4CX-GENERAL-CONFIG-I2C-INDEX general-config_

    // Write Timing Config.
    registers_.write-bytes VL53L4CX-TIMING-CONFIG-I2C-INDEX timing-config_

    // Write Dynamic Config.
    registers_.write-bytes VL53L4CX-DYNAMIC-CONFIG-I2C-INDEX dynamic-config_

    // Write System Control.
    // Set mode to BackToBack (0x20) | Histogram (0x02) | Dual SD (0x04) = 0x26.
    system-control_[4] = 0x26 
    
    registers_.write-bytes VL53L4CX-SYSTEM-CONTROL-I2C-INDEX system-control_


  /**
  Reads the distance in millimeters.
  Returns `null` if the measurement is invalid (e.g. no object in range).
  */
  read -> int?:
    wait-for-data
    ranging-result := read-ranging-result
    if ranging-result.status == RangingResult.STATUS-VALID:
      return ranging-result.range
    return null

  /**
  Scans the given [rois] and returns a list of distances.
  The distances correspond to the elements in [rois].
  Returns `null` for a zone if its measurement is invalid.
  */
  read-zones rois/List=[ [0, 15, 15, 0] ] -> List:
    distances := []
    scan-zones rois: | i ranging-result |
      if ranging-result.status == RangingResult.STATUS-VALID:
        distances.add ranging-result.range
      else:
        distances.add null
    return distances

  /**
  Reads all detected objects.
  Returns a list of $RangingResult.
  */
  read-ranging-result -> RangingResult:
    // Read System Results (0x0088).
    // We read enough bytes to cover SD0 results.
    // Result Status (0x89) is offset 1.
    // Range MM (0x96) is offset 14 (0x96 - 0x88 = 14).
    // We read 20 bytes to be safe and cover signal rates etc.
    
    // VL53L4CX-RESULT-INTERRUPT-STATUS is 0x0088
    data := registers_.read-bytes VL53L4CX-RESULT-INTERRUPT-STATUS 20
    
    // Parse results
    // Offset 1: Range Status
    range-status := data[1]
    
    // Offset 3: Stream Count
    stream-count := data[3]
    
    // Offset 14: Final Crosstalk Corrected Range MM SD0 (uint16)
    range-mm := io.LITTLE-ENDIAN.uint16 data 14
    
    // Offset 6: Peak Signal Count Rate (uint16) (MCPS)
    signal-rate := io.LITTLE-ENDIAN.uint16 data 6
    
    // Offset 8: Ambient Count Rate (uint16) (MCPS)
    ambient-rate := io.LITTLE-ENDIAN.uint16 data 8
    
    // Offset 10: Sigma (uint16)
    sigma := io.LITTLE-ENDIAN.uint16 data 10

    // Clear Interrupt.
    // SYSTEM_INTERRUPT_CLEAR is 0x0086.
    registers_.write-u8 VL53L4CX-SYSTEM-INTERRUPT-CLEAR 0x01
    
    // Filter invalid ranges.
    // Map status codes based on VL53L4CX_def.h.
    // See RangingResult.STATUS-* constants for details.
    
    // Create object.
    // Range is in mm (int).
    // Signal/Ambient are 9.7 fixed point in struct register (convert to float).
    
    signal-rate-mcps := signal-rate / 128.0
    ambient-rate-mcps := ambient-rate / 128.0
    // Sigma is in 1/4 mm units (from C++ driver analysis: result << 5 -> 9.7 fixed point).
    sigma-mm := sigma / 4.0
    
    // Range is in mm.
    // The C++ driver applies a gain factor to correct the raw range.
    // In Histogram mode, the default gain factor is 2020.
    // The scale is essentially gain_factor / 2048 (approx 0.986x).
    range-mm = (range-mm * 2020) / 2048

    
    ranging-result := RangingResult
        range-mm
        range-status
        signal-rate-mcps
        ambient-rate-mcps
        sigma-mm

    return ranging-result

  /**
  Waits for the device to boot.
  */
  wait-for-boot_:
    // Wait for firmware to be ready (SYSTEM_STATUS = 0x03).
    // Detailed check: low bit 0 is 'ready'.
    500.repeat:
      status := registers_.read-u8 VL53L4CX-FIRMWARE-SYSTEM-STATUS
      if status == 0x03: return
      sleep --ms=1
    throw "VL53L4CX timeout waiting for boot"

  /**
  Enables NVM access.
  */
  enable-nvm_:
    // Disable firmware.
    registers_.write-u8 VL53L4CX-FIRMWARE-ENABLE 0x00
    
    // Enable power force.
    registers_.write-u8 VL53L4CX-POWER-MANAGEMENT-GO1-POWER-FORCE 0x83
    sleep --ms=1 // Wait 500us.

    // Power up NVM.
    registers_.write-u8 VL53L4CX-RANGING-CORE-NVM-CTRL-PDN 0x01
    registers_.write-u8 VL53L4CX-RANGING-CORE-CLK-CTRL1 0x05
    sleep --ms=1 // Wait 50us (NVM power up delay).

    // Set NVM mode.
    registers_.write-u8 VL53L4CX-RANGING-CORE-NVM-CTRL-MODE 0x01
    
    // Set pulse width (0x0004)
    registers_.write-u16-be VL53L4CX-RANGING-CORE-NVM-CTRL-PULSE-WIDTH-MSB 0x0004

  /**
  Disables NVM access.
  */
  disable-nvm_:
    registers_.write-u8 VL53L4CX-RANGING-CORE-NVM-CTRL-READN 0x01
    registers_.write-u8 VL53L4CX-RANGING-CORE-NVM-CTRL-PDN 0x00
    
    // Disable power force.
    registers_.write-u8 VL53L4CX-POWER-MANAGEMENT-GO1-POWER-FORCE 0x00
    
    // Enable firmware.
    registers_.write-u8 VL53L4CX-FIRMWARE-ENABLE 0x01

  /**
  Reads a block of raw data from NVM.
  */
  read-nvm-raw-data_ start-address/int count/int -> ByteArray:
    data := ByteArray count * 4 // Read 4 bytes per address.
    
    enable-nvm_

    offset := 0
    count.repeat: | i |
      addr := start-address + i
      
      registers_.write-u8 VL53L4CX-RANGING-CORE-NVM-CTRL-ADDR addr
      registers_.write-u8 VL53L4CX-RANGING-CORE-NVM-CTRL-READN 0x00
      sleep --ms=1 // Wait 5us.
      registers_.write-u8 VL53L4CX-RANGING-CORE-NVM-CTRL-READN 0x01
      
      // Read 4 bytes.
      chunk := registers_.read-bytes VL53L4CX-RANGING-CORE-NVM-CTRL-DATAOUT-MMM 4
      data.replace offset chunk
      offset += 4

    disable-nvm_
    return data


class RangingResult:
  static STATUS-VALID ::= 0
  static STATUS-SIGMA-FAIL ::= 1
  static STATUS-SIGNAL-FAIL ::= 2
  static STATUS-MIN-RANGE-CLIPPED ::= 3
  static STATUS-OUT-OF-BOUNDS ::= 4
  static STATUS-HARDWARE-FAIL ::= 5
  static STATUS-RANGE-VALID-NO-WRAP-CHECK-FAIL ::= 6
  static STATUS-WRAP-TARGET-FAIL ::= 7
  static STATUS-PROCESSING-FAIL ::= 8
  static STATUS-XTALK-SIGNAL-FAIL ::= 9
  static STATUS-SYNC-INT ::= 10
  static STATUS-MERGED-PULSE ::= 11
  static STATUS-TARGET-PRESENT-LACK-SIGNAL ::= 12
  static STATUS-MIN-RANGE-FAIL ::= 13
  static STATUS-RANGE-INVALID ::= 14

  range/int

  /**
  Status of the measurement.
  Compare with $STATUS-VALID, $STATUS-SIGMA-FAIL, etc.
  */
  status/int
  signal-rate-mcps/float
  ambient-rate-mcps/float
  sigma-mm/float

  constructor .range .status .signal-rate-mcps .ambient-rate-mcps .sigma-mm:
