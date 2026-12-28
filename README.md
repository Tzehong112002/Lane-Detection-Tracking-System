# Lane Detection & Tracking System

A computer vision final year project by **Tan Tze Hong**.

A Python desktop application that combines lane detection and vehicle detection with a PyQt5 dashboard, GPS tracking, map visualisation, route logging, weather information, voice commands and optional emergency notifications.

> Academic prototype for demonstrations and controlled testing. It is not a certified driver-assistance or emergency-response system.

## Technologies

- Python 3.10 (recommended), PyQt5 and PyQtWebEngine
- PyTorch, OpenCV, YOLOv5 and Ultra-Fast Lane Detection (TuSimple)
- PySerial / NMEA GPS, Folium, OpenStreetMap and OpenWeather
- Google Cloud Speech-to-Text and Twilio (optional integrations)
- ReportLab, Selenium and Matplotlib

## Clone and run

### 1. Clone the repository

Install Git and Python 3.10, then use PowerShell on Windows:

```powershell
git clone https://github.com/Tzehong112002/Lane-Detection-Tracking-System.git
cd Lane-Detection-Tracking-System
```

The source repository is public, so anyone can clone it without requesting access. The original model files and test recordings are stored separately in a private archive.

### 2. Create a virtual environment

```powershell
py -3.10 -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
```

### 3. Install dependencies

CPU-only installation:

```powershell
python -m pip install torch==2.0.1 torchvision==0.15.2 --index-url https://download.pytorch.org/whl/cpu
python -m pip install -r road_lane/requirements-windows.txt
```

For a compatible NVIDIA CUDA 11.8 setup, use the matching CUDA wheels instead of the CPU command:

```powershell
python -m pip install torch==2.0.1 torchvision==0.15.2 --index-url https://download.pytorch.org/whl/cu118
python -m pip install -r road_lane/requirements-windows.txt
```

The original 2023 environment is recorded in `road_lane/requirements.txt`. It contains historical local Conda file paths and a CUDA-specific PyTorch build, so the supplemental Windows install list is recommended over installing it directly. Dependencies and runtime compatibility have not been tested in a clean Windows environment.

### 4. Restore model weights

The model files are intentionally not committed as normal Git objects. Authorized collaborators can download the original trusted weights from the [private project asset release](https://github.com/Tzehong112002/Lane-Detection-Tracking-System-Assets/releases/tag/v1.0.0-assets) and place them in these exact relative paths. The public repository alone does not include trained weights.

| Required for the application | Destination |
| --- | --- |
| TuSimple lane detector | `road_lane/lane_model/tusimple_18.pth` |
| YOLOv5 weights | `road_lane/yolov5s.pt` |

The private release also contains optional model variants (`vehicle_model.pt`, `yolov5s.onnx`, `yolov5s_simplified.onnx`) for `road_lane/`, and four test recordings (`IMG_1289.mov`, `test5.mp4`, `rain.mkv`, `winding.mkv`) for `road_lane/videoTest/`. Restore them only if needed. GPU availability is detected automatically.

### 5. Configure local hardware and optional services

- The original GPS serial port is `COM3` (9600 baud), and the camera index is `1`. These may need adjustment in `road_lane/Final.py` for your computer.
- A microphone is used by the original desktop application.
- Weather, voice recognition and messaging credentials are **not** bundled. Supply your own local configuration when needed; never commit credentials.

PowerShell configuration example (replace placeholders with your own values):

```powershell
$env:OPENWEATHER_API_KEY = "YOUR_API_KEY"
$env:TWILIO_ACCOUNT_SID = "YOUR_ACCOUNT_SID"
$env:TWILIO_AUTH_TOKEN = "YOUR_AUTH_TOKEN"
$env:TWILIO_WHATSAPP_FROM = "whatsapp:YOUR_CONFIGURED_SENDER"
$env:SPEECH_CREDENTIALS_PATH = "C:\path\to\your-service-account.json"
```

Messaging remains disabled unless enabled in the application's settings with a configured recipient. Do not use real emergency contacts during development. The default speech credential location is `road_lane/voice/voiceKey.json`, a file ignored by Git.

### 6. Launch the application

From the **repository root** (not inside the `road_lane` directory):

```powershell
python road_lane/Final.py
```

The original code uses root-relative paths and Windows-specific audio functionality. The application has not been validated on macOS or Linux. Use prerecorded or controlled test inputs, not live driving.

## Project structure

```text
Lane-Detection-Tracking-System/
├── README.md
├── .gitignore
├── ReadMe.txt                      # Original project notes
├── weather_icon.png
└── road_lane/
    ├── Final.py                    # Desktop application entry point
    ├── requirements.txt            # Original dependency snapshot
    ├── requirements-windows.txt    # Installation list for the GUI
    ├── LICENSE                     # Original upstream licence
    ├── models/                     # YOLOv5 model definitions
    ├── ultrafastLaneDetector/      # Lane detection implementation
    ├── utils/                      # YOLOv5 utility modules
    ├── classify/                   # Classification tools
    ├── segment/                    # Segmentation tools
    ├── data/                       # Dataset configs and sample images
    ├── icons/                      # Application icons
    └── imges/                      # Lane indicators
```

## Working with Git

Fetch the latest changes:

```bash
git pull origin main
```

After modifying your local source, review files before committing:

```bash
git status
git add .
git diff --cached
git commit -m "Describe your changes"
git push origin main
```

Keep trained weights, test recordings, local reports, route data and credentials out of normal commits. If sharing large model files is necessary, manage them with Git LFS or a separate authorized asset storage location.

## Import and privacy notes

Source code, configuration, original licence and UI assets were imported from the original project folder. For privacy, hardcoded weather/Twilio credentials, phone numbers, fixed GPS fallback coordinates and generated GPS outputs were removed from this repository copy. The private speech service-account file, trained model weights, recordings, reports, original .git history and Python caches are excluded. The original source archive is retained separately; model weights and test media were verified and backed up in the private asset release.

## Attribution

The original YOLOv5 code and its upstream GNU AGPL v3 licence are preserved under `road_lane/`. Retain the original copyright notices and applicable licence terms when redistributing. No new licence has been assigned to the author's original work.
