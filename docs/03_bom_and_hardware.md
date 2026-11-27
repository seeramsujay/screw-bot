# Bill of Materials (BOM) & Component Trade-Offs

## 1. Rover Bill of Materials (Expendable Mobile Node)
All prices are estimated retail unit costs in Indian Rupees ($\text{INR}$) for single-unit prototyping. Total rover hardware cost targets **under $\text{INR } 7,000$**.

| Subsystem | Component | Specification | Qty | Est. Cost ($\text{INR}$) | Notes & Sourcing |
| :--- | :--- | :--- | :---: | :---: | :--- |
| **Compute & Vision** | ESP32-S3-CAM Dev Board | Dual-core LX7, PSRAM, OV2640/OV3660 camera | 1 | 950 | Runs 100 Hz control + raw UDP MJPEG (`WIFI_PS_NONE`). |
| **Sensors (Pose)** | 6-Axis IMU Module | MPU6050 or ICM-42688-P (I2C/SPI) | 1 | 220 | Use Z-axis gyro for heading during under-car occlusion. |
| **Drivetrain** | N20 / 25GA Geared DC Motors + Magnetic Encoders | 12V/6V 150–200 RPM with quadrature Hall encoders | 2 | 1,100 | Provides $\sim 0.25\text{–}0.35\text{ m/s}$ cruise speed & odometry. |
| **Drivetrain** | Dual H-Bridge Motor Driver | TB6612FNG (low voltage drop, MOSFET) | 1 | 180 | Avoid L298N (excessive heat and voltage loss). |
| **Drivetrain** | High-Traction Rubber Wheels + Ball Caster | $60\text{ mm}$ diameter silicone/rubber tires + rear caster | 2+1 | 350 | Silicone tires resist oil slip better than hard plastic. |
| **Magnetic Drum** | N42 Neodymium Block Magnets | $18\text{ mm} \times 10\text{ mm} \times 10\text{ mm}$ N42 NdFeB blocks | 16 | 1,200 | Arranged in 4-segment Halbach array ($\lambda = 36\text{ mm}$). |
| **Magnetic Drum** | Drum Shell + PTFE Wear Sleeve + Bearings | $70\text{ mm}$ OD thin aluminum/SS tube + $0.2\text{ mm}$ PTFE sheet + 6802 bearings | 1 | 550 | Smooth PTFE sleeve prevents oily iron swarf buildup. |
| **Magnetic Drum** | Drum Drive Gearmotor | 6V 60–100 RPM micro metal gearmotor | 1 | 320 | Continuously rotates outer shell past stationary stator. |
| **Sorter & Bins** | 3D-Printed Chassis, Chute & 3 Slide-Out Bins | PETG filament ($\sim 450\text{ g}$) + $0.5\text{ mm}$ PTFE chute liner | 1 | 600 | PETG resists oil/grease better than standard PLA. |
| **Sorter Agitation** | 3V Coin Vibration Motor + Silicone Grommets | $10\text{ mm}$ pancake ERM vibrator | 1 | 60 | Breaks oil-film stiction on flat washers and M3 screws. |
| **Bin Sensors** | Piezoelectric Discs + Conditioning IC Kit | $4 \times 27\text{ mm}$ piezo discs + LM324/TLV2772 + 74HC123 + BAT54S | 1 | 220 | 3 bin baffles + 1 chassis frame reference disc. |
| **Safety Bumper** | Top-Lip Contact Microswitches | Sub-miniature lever microswitches wired in parallel | 2 | 60 | Detects low exhaust pipes ($< 105\text{ mm}$) under cars. |
| **Illumination & Lens** | Warm/White LED Ring + Linear Polarizer + Glass Slide | 5V LED ring + linear polarizer film + microscope glass slide | 1 | 280 | Cross-polarization kills oil glare; glass slide protects lens. |
| **Power System** | 2S LiPo/Li-Ion Pack + Dual Buck Converters | 7.4V 2200mAh LiPo + 5V 3A UBEC + 3.3V LDO | 1 | 850 | Dedicated 5V 2A rail prevents ESP32-S3 Wi-Fi brownouts. |
| **TOTAL ROVER** | | | | **$\approx 6,940$** | **Complete expendable mobile unit** |

---

## 2. Dock PC & Infrastructure Requirements (Existing / Reusable)

| Component | Specification | Est. Cost ($\text{INR}$) | Notes |
| :--- | :--- | :---: | :--- |
| **Ceiling CCTV Camera** | Existing 1080p RTSP IP Camera mounted at $3.0\text{–}4.0\text{ m}$ height | $0$ (Existing) | Configure fixed exposure and H.264 CBR stream; off-nadir $\le 45^\circ$. |
| **Compute Dock PC** | Existing Linux/Windows Laptop or Mini-PC (Intel Core i5/i7 or Core Ultra, 8+ GB RAM) | $0$ (Existing) | Runs OpenCV, DC-EKF, OpenVINO YOLO11n/26n, Fields2Cover, and FastAPI. |
| **Fiducial Marker Plate** | Matte vinyl printed `DICT_4X4_50` ($150\text{ mm}$) or `tagStandard41h12` ($170\text{ mm}$) | 100 | Mount flat on rover top deck ($Z = 95\text{ mm}$) with $20\text{ mm}$ white border. |
| **Calibration Target** | Rigid A3/A2 ChArUco board + $8\text{–}12$ floor corner stickers | 150 | Used once during initial ceiling camera calibration. |

---

## 3. Key Component Trade-Off Decisions

### 3.1 Onboard Video Link: ESP32-S3-CAM UDP vs. 5.8 GHz Analog FPV
* **Primary Choice — ESP32-S3-CAM Raw UDP MJPEG ($\sim 95\text{ ms}$ latency):**
  * *Pros:* Zero extra RF transmitter hardware; sharp $800 \times 600$ digital frames preserve thread edges on small M3 screws; single-board BOM savings ($\sim 2,500\text{–}5,000\text{ INR}$ saved over diversity analog UVC receivers).
  * *Mitigation:* Disable Wi-Fi modem sleep (`esp_wifi_set_ps(WIFI_PS_NONE)`), fragment JPEG frames into $512\text{ B}$ UDP packets, and bypass `cv2.VideoCapture` HTTP buffering with a custom Python `asyncio` UDP reassembler.
* **Fallback Choice — 5.8 GHz Micro AIO VTX + ROTG02 Diversity USB UVC Receiver ($\sim 100\text{ ms}$ latency):**
  * *When to switch:* If the garage suffers heavy 2.4 GHz Wi-Fi congestion that drops telemetry packets. Moving video to $5645\text{–}5945\text{ MHz}$ leaves 2.4 GHz completely clear for rover control.

### 3.2 Bin-Drop Sensor: Differential Piezo Baffle vs. IR / Inductive
* **IR Break-Beam:** Rejected as primary sensor because oily mist and fine iron dust rapidly coat emitter/receiver lenses, causing false triggers.
* **Inductive Proximity:** Rejected because low-cost inductive sensors have narrow $2\text{–}4\text{ mm}$ sensing ranges; widening the chute throat to prevent bolt jams allows small M3 screws to fall outside the sensing cone.
* **Selected — Differential Piezo Baffle:** Bare $27\text{ mm}$ piezo discs are mounted on the **dry underside** of sealed $45^\circ$ aluminum/PETG deflector baffles inside each bin throat. Every falling screw physically strikes the baffle regardless of size ($0.48\text{ g}$ to $88\text{ g}$). A 4th identical piezo disc bonded to the main chassis frame acts as a noise-cancellation reference: any bin trigger occurring within $\pm 10\text{ ms}$ of a frame shock (concrete joints or chute vibrator) is rejected in hardware/firmware.