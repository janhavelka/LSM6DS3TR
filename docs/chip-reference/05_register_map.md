# Register Map

> Source confidence: vendor fact except where the ST documents contradict one
> another; those cases link to the [ambiguity ledger](12_source_ambiguities.md).
> Library status: only fields owned by `DeviceProfile` or an explicit bounded
> operation are production-supported.

## Core User Registers

| Address | Name | Type | Default | Notes | Source |
|---:|---|---|---:|---|---|
| `0x01` | `FUNC_CFG_ACCESS` | R/W | `0x00` | Select embedded-function register bank access. | Datasheet, p. 53 |
| `0x06..0x0A` | `FIFO_CTRL1..5` | R/W | `0x00` | FIFO threshold, decimation, ODR, and mode. | Datasheet, pp. 54-58 |
| `0x0B` | `DRDY_PULSE_CFG_G` | R/W | `0x00` | Data-ready pulse mode and wrist-tilt route to INT2. | Datasheet, p. 59 |
| `0x0D` | `INT1_CTRL` | R/W | `0x00` | Route DRDY, FIFO, boot, and motion signals to INT1. | Datasheet, p. 59 |
| `0x0E` | `INT2_CTRL` | R/W | `0x00` | Route DRDY, FIFO, temperature, and step signals to INT2. | Datasheet, p. 60 |
| `0x0F` | `WHO_AM_I` | R | `0x6A` | Fixed identity. | Datasheet, p. 60 |
| `0x10` | `CTRL1_XL` | R/W | `0x00` | Accelerometer ODR, full scale, bandwidth. | Datasheet, p. 61 |
| `0x11` | `CTRL2_G` | R/W | `0x00` | Gyroscope ODR and full scale. | Datasheet, p. 62 |
| `0x12` | `CTRL3_C` | R/W | `0x04` | BOOT, BDU, interrupt polarity/output type, SPI mode, auto-increment, endian, software reset. | Datasheet, pp. 49, 63 |
| `0x13` | `CTRL4_C` | R/W | `0x00` | Gyro sleep, all interrupts on INT1, data-ready mask, I2C disable, gyro LPF1 enable. | Datasheet, p. 64 |
| `0x14` | `CTRL5_C` | R/W | `0x00` | Rounding, DEN polarity, gyro/accel self-test. | Datasheet, pp. 64-65 |
| `0x15` | `CTRL6_C` | R/W | `0x00` | Accelerometer high-performance disable, user-offset weight, gyro LPF1 bandwidth. | Datasheet, p. 66 |
| `0x16` | `CTRL7_G` | R/W | `0x00` | Gyro high-performance disable and high-pass filter. | Datasheet, p. 67 |
| `0x17` | `CTRL8_XL` | R/W | `0x00` | Accelerometer LPF/HPF and 6D filter options. | Datasheet, pp. 67-68 |
| `0x18` | `CTRL9_XL` | R/W | ambiguous | DEN stamping and soft-iron correction enable. Table 19 says `0x00`, while Table 75 field defaults imply `0xE0`; configure explicitly rather than relying on reset state. | Datasheet, pp. 49, 68; [ambiguity ledger](12_source_ambiguities.md) |
| `0x19` | `CTRL10_C` | R/W | `0x00` | Embedded function enable bits, including pedometer/tilt/wrist tilt. | Datasheet, p. 69 |
| `0x1E` | `STATUS_REG` | R | output | Temperature, gyro, and accel data-available bits. | Datasheet, p. 72 |
| `0x20..0x2D` | output registers | R | output | Temperature, gyro, and accel output words, including `OUT_TEMP_L`, `OUTX_L_G`, and `OUTX_L_XL`. | Datasheet, pp. 73-76 |
| `0x3A..0x3F` | FIFO status/data | R | output | FIFO level/status and FIFO data output, including `FIFO_STATUS1`, `FIFO_STATUS2`, `FIFO_STATUS3`, `FIFO_STATUS4`, `FIFO_DATA_OUT_L`, and `FIFO_DATA_OUT_H`. | Datasheet, pp. 79-81 |
| `0x58..0x5F` | interrupt config | R/W | `0x00` | Tap, 6D, wake-up, free-fall, routing. | Datasheet, pp. 51, 88-93 |
| `0x73..0x75` | `X/Y/Z_OFS_USR` | R/W | `0x00` | Accelerometer user offset correction. | Datasheet, p. 52 |

## Key Field Encodings

| Field | Encoding | Source |
|---|---|---|
| `CTRL1_XL.FS_XL` | `00` +/-2 g; `01` +/-16 g; `10` +/-4 g; `11` +/-8 g. | Datasheet, p. 61 |
| `CTRL2_G.FS_G` | `00` 245 dps; `01` 500 dps; `10` 1000 dps; `11` 2000 dps; `FS_125=1` selects 125 dps. | Datasheet, p. 62 |
| `CTRL3_C.BDU` | `0` allows continuous updates. With `1`, reading either byte holds that pair until both bytes have been read. Unread pairs continue to update. | Datasheet, p. 63 and AN5130 §4.4, p. 25 |
| `CTRL3_C.IF_INC` | `0` disabled; `1` auto-increment enabled. Default is enabled. | Datasheet, p. 63 |
| `CTRL3_C.SW_RESET` | Set to 1 to reset; bit clears automatically. | Datasheet, p. 63 |
| `FIFO_CTRL5.FIFO_MODE` | `000` bypass, `001` FIFO stops when full, `011` continuous-to-FIFO, `100` bypass-to-continuous, `110` continuous overwrite. | Datasheet, p. 58 |
| `CTRL4_C.DRDY_MASK` | Masks data-ready during accelerometer LPF1 and gyroscope LPF2 settling only. | Datasheet, p. 64 and AN5130 §4.3.1, p. 24 |
| `FIFO_CTRL2.TIMER_PEDO_FIFO_EN` / `FIFO_TEMP_EN` | Bits 7/3 select mutually exclusive timestamp-plus-step / temperature fourth datasets. | Datasheet, p. 55; AN5130, pp. 94-95 |
| `FIFO_CTRL2.TIMER_PEDO_FIFO_DRDY` | Bit 6 selects step-event instead of internal triggering for all enabled FIFO datasets when `MASTER_CONFIG.DATA_VALID_SEL_FIFO=0`. | Datasheet, p. 55; AN5130, p. 87 |
| `FIFO_CTRL4.DEC_DS4_FIFO` | Bits 5:3 select disabled or factors 1/2/3/4/8/16/32 for the complete three-word fourth record. | Datasheet, p. 57 |
| `CTRL10_C.TIMER_EN`, `PEDO_EN`, `FUNC_EN`, `PEDO_RST_STEP` | Bits 5/4/2/1; reset-step must be explicitly cleared by software. | Datasheet, p. 69; AN5130, p. 50 |
| `WAKE_UP_DUR.TIMER_HR` | Bit 4 selects 6.4 ms (0) or 25 us (1) timestamp ticks; establish before counter enable. | Datasheet, p. 90; AN5130, p. 57 |

The fixed timestamp/step policy owns bank-A `CONFIG_PEDO_THS_MIN` (`0x0F`,
explicit `0x10`), `PEDO_DEB_REG` (`0x14`, `0x6E`) and `STEP_COUNT_DELTA`
(`0x15`, `0x00`). Bank-A is selected with `FUNC_CFG_ACCESS=0x80`; main bank
is `0x00`. All embedded-bank modifications require both sensors powered down
(datasheet p. 97). `CONFIG_PEDO_THS_MIN` has a five-bit threshold and `PEDO_FS`
in bit 7, with bits 6:5 reserved (p. 103); debounce fields are 13 units of
80 ms and six steps (p. 104). These parameters are a fixed production policy,
not an arbitrary embedded-bank register API.

## ODR Encodings

| Field value | Accelerometer `ODR_XL` with `XL_HM_MODE=1` | Accelerometer `ODR_XL` with `XL_HM_MODE=0` | Gyroscope `ODR_G` with `G_HM_MODE=1` | Gyroscope `ODR_G` with `G_HM_MODE=0` | Source |
|---:|---:|---:|---:|---:|---|
| `0000` | Power-down | Power-down | Power-down | Power-down | Datasheet, pp. 61-62 |
| `0001` | 12.5 Hz | 12.5 Hz | 12.5 Hz | 12.5 Hz | Datasheet, pp. 31, 61-62 |
| `0010` | 26 Hz | 26 Hz | 26 Hz | 26 Hz | Datasheet, pp. 31, 61-62 |
| `0011` | 52 Hz | 52 Hz | 52 Hz | 52 Hz | Datasheet, pp. 31, 61-62 |
| `0100` | 104 Hz normal | 104 Hz high-performance | 104 Hz normal | 104 Hz high-performance | Datasheet, pp. 31, 61-62 |
| `0101` | 208 Hz normal | 208 Hz high-performance | 208 Hz normal | 208 Hz high-performance | Datasheet, pp. 31, 61-62 |
| `0110` | 416 Hz high-performance | 416 Hz high-performance | 416 Hz high-performance | 416 Hz high-performance | Datasheet, pp. 31, 61-62; AN5130, pp. 10-11 |
| `0111` | 833 Hz high-performance | 833 Hz high-performance | 833 Hz high-performance | 833 Hz high-performance | Datasheet, pp. 31, 61-62; AN5130, pp. 10-11 |
| `1000` | 1.66 kHz high-performance | 1.66 kHz high-performance | 1.66 kHz high-performance | 1.66 kHz high-performance | Datasheet, pp. 31, 61-62; AN5130, pp. 10-11 |
| `1001` | 3.33 kHz high-performance | 3.33 kHz high-performance | 3.33 kHz high-performance | 3.33 kHz high-performance | Datasheet, pp. 31, 61-62; AN5130, pp. 10-11 |
| `1010` | 6.66 kHz high-performance | 6.66 kHz high-performance | 6.66 kHz high-performance | 6.66 kHz high-performance | Datasheet, pp. 31, 61-62; AN5130, pp. 10-11 |
| `1011` | 1.6 Hz low-power-only | 12.5 Hz high-performance | not available | not available | Datasheet, pp. 61-62 |
| `11xx` | not allowed | not allowed | not available | not available | Datasheet, pp. 61-62 |

`XL_HM_MODE=1` and `G_HM_MODE=1` request low-power/normal behavior only where
that mode exists. For ODR encodings above 208 Hz, the tables select
high-performance operation regardless of the HM bit. The library still rejects
a public `LOW_POWER_NORMAL` request above 208 Hz because silicon cannot honor
the requested mode; the register encoding itself is not invalid.

## Offset Registers

`X_OFS_USR` (`0x73`), `Y_OFS_USR` (`0x74`), and `Z_OFS_USR` (`0x75`) are signed 8-bit two's-complement accelerometer user offsets in range -127..+127. The weight is selected by `CTRL6_C.USR_OFF_W`: 2^-10 g/LSB (0.9765625 mg/LSB, nominally 1 mg) when `0`, or 2^-6 g/LSB (15.625 mg/LSB, nominally 16 mg) when `1`. X and Y register values are added to measured acceleration; Z is subtracted. Source: datasheet, pp. 66, 96.

## Extended User Register Anchors

These anchors keep the compact notes connected to the wider user register map without duplicating every bit table from the datasheet.

`CommandTable.h` and any register generator/checker should be verified against datasheet Table 19 and the specific register pages, not against compressed range rows in this compact note.

| Address | Register anchor | Role | Source |
|---:|---|---|---|
| `0x04` | `SENSOR_SYNC_TIME_FRAME` | Sensor synchronization timing frame. | Datasheet, p. 53 |
| `0x05` | `SENSOR_SYNC_RES_RATIO` | Sensor synchronization resolution ratio. | Datasheet, p. 54 |
| `0x1A` | `MASTER_CONFIG` | Sensor-hub master control, pass-through, pull-up, and data-valid behavior. | Datasheet, p. 69 |
| `0x1B` | `WAKE_UP_SRC` | Wake-up, sleep state, and free-fall event source. | Datasheet, p. 70 |
| `0x1C` | `TAP_SRC` | Single/double tap and tap-axis source. | Datasheet, p. 71 |
| `0x1D` | `D6D_SRC` | 6D orientation event source. | Datasheet, p. 72 |
| `0x40..0x42` | `TIMESTAMP0_REG`, `TIMESTAMP1_REG`, `TIMESTAMP2_REG` | 24-bit timestamp output. | Datasheet, pp. 82-83 |
| `0x49..0x4C` | `STEP_TIMESTAMP_L`, `STEP_TIMESTAMP_H`, `STEP_COUNTER_L`, `STEP_COUNTER_H` | Step timestamp and 16-bit step counter output. | Datasheet, pp. 83-84 |
| `0x4D..0x52` | `SENSORHUB13_REG`, `SENSORHUB14_REG`, `SENSORHUB15_REG`, `SENSORHUB16_REG`, `SENSORHUB17_REG`, `SENSORHUB18_REG` | Sensor-hub output continuation registers. | Datasheet, pp. 84-86 |
| `0x53` | `FUNC_SRC1` | Pedometer, step overflow, significant motion, tilt, and sensor-hub end-op flags. | Datasheet, p. 86 |
| `0x54` | `FUNC_SRC2` | Wrist-tilt and slave event source flags. | Datasheet, p. 86 |
| `0x55` | `WRIST_TILT_IA` | Wrist-tilt interrupt source. | Datasheet, p. 87 |
| `0x58..0x5F` | `TAP_CFG`, `TAP_THS_6D`, `INT_DUR2`, `WAKE_UP_THS`, `WAKE_UP_DUR`, `FREE_FALL`, `MD1_CFG`, `MD2_CFG` | Tap, 6D, wake-up, free-fall, and motion interrupt configuration. | Datasheet, pp. 88-93 |
| `0x60` | `MASTER_CMD_CODE` | Sensor-hub master command code. | Datasheet, p. 94 |
| `0x61` | `SENS_SYNC_SPI_ERROR_CODE` | Sensor-sync SPI error code. | Datasheet, p. 94 |
| `0x66..0x6B` | `OUT_MAG_RAW_X_L`, `OUT_MAG_RAW_X_H`, `OUT_MAG_RAW_Y_L`, `OUT_MAG_RAW_Y_H`, `OUT_MAG_RAW_Z_L`, `OUT_MAG_RAW_Z_H` | External magnetometer raw output words exposed through the sensor-hub path. | Datasheet, pp. 94-95 |

## Supported Interrupt Field Ownership

| Register | Owned supported fields | Source |
|---|---|---|
| `CTRL3_C` | `H_LACTIVE[5]`, `PP_OD[4]`, composed with the existing BDU/IF_INC policy | Datasheet p. 63 |
| `CTRL4_C` | `INT2_on_INT1[5]`, composed with gyro sleep, LPF1 and DRDY-mask fields | Datasheet p. 64 |
| `DRDY_PULSE_CFG_G` | `DRDY_PULSED[7]`; wrist-tilt bit stays zero | Datasheet p. 59 |
| `INT1_CTRL` | DRDY_XL/G, FTH, FIFO_OVR, FULL_FLAG, STEP_DETECTOR (`0xBB`) | Datasheet p. 59 |
| `INT2_CTRL` | DRDY_XL/G/TEMP, FTH, FIFO_OVR, FULL_FLAG, STEP_COUNT_OV (`0x7F`) | Datasheet p. 60 |
| `TAP_CFG` | `INTERRUPTS_ENABLE[7]` for orientation and global `LIR[0]` | Datasheet p. 88 |
| `TAP_THS_6D` | `D4D_EN[7]`, `SIXD_THS[6:5]`; tap threshold stays zero | Datasheet p. 89; ambiguity ledger |
| `MD1_CFG` / `MD2_CFG` | INT1 timer/6D (`0x05`), INT2 6D (`0x04`) | Datasheet pp. 92-93 |

These stable bits enter the existing managed image and complete readback.
Mutable source flags and timestamp/step reset commands do not enter equality
checks. Nonzero raw diagnostic writes to any of the four route registers are
rejected; typed profiles cannot be bypassed by supplying unsupported masks.
The dedicated wrist-tilt route (`DRDY_PULSE_CFG_G[0]`), DEN-DRDY route
(`CTRL4_C[4]`) and sensor-hub Master-DRDY route (`MASTER_CONFIG[7]`) are also
rejected by raw diagnostics. Their definitions are in datasheet Tables 43,
58 and 78-79, pp. 59, 64 and 69-70. This preserves supported motion DRDY pulse
control in bit 7 and INT2 combining in CTRL4_C bit 5.

## Typed filter fields

The profile composes CTRL1_XL `LPF1_BW_SEL[1]` / `BW0_XL[0]`,
CTRL4_C `LPF1_SEL_G[1]`, CTRL6_C `FTYPE[1:0]`, CTRL7_G
`HP_EN_G[6]` / `HPM_G[5:4]`, and CTRL8_XL `LPF2_XL_EN[7]`,
`HPCF_XL[6:5]`, `HP_REF_MODE[4]`, `INPUT_COMPOSITE[3]`,
`HP_SLOPE_XL_EN[2]`, `LOW_PASS_ON_6D[0]`. CTRL8_XL bit 1 stays zero.
Sources: datasheet pp.61,64,66-68; AN5130 Tables9/11/16. Complete managed
readback verifies these fields alongside offset, interrupt and counter fields.
See [filter paths and qualification](09_filters_and_settling.md) for canonical
combination rules and the explicit unqualified gyro HPF boundary.
