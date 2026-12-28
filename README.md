# Lane Detection & Tracking System

A computer vision final year project by Tan Tze Hong, built around Python, lane detection and deep learning. The original project contains a YOLOv5-based computer vision stack, lane detector modules and a desktop application.

> **Import status:** The repository has been initialized, but the original source files and model assets have not yet been imported. The setup instructions below describe the files observed in the original project folder and will need to be verified after import.

## Getting started

### 1. Clone the repository

Install [Git](https://git-scm.com/), then run:

```bash
git clone https://github.com/Tzehong112002/Lane-Detection-Tracking-System.git
cd Lane-Detection-Tracking-System
```

This is a private repository. You must sign in to GitHub with an account that has repository access.

### 2. Create a Python virtual environment

Use a Python version compatible with the project's original dependencies. After the source is imported, review `road_lane/requirements.txt` before installing.

Windows (PowerShell):

```powershell
python -m venv .venv
.venv\Scripts\Activate.ps1
```

macOS / Linux:

```bash
python3 -m venv .venv
source .venv/bin/activate
```

### 3. Install dependencies

From the repository root:

```bash
python -m pip install --upgrade pip
python -m pip install -r road_lane/requirements.txt
```

### 4. Model weights and configuration

Restore the required trained weights into their original relative paths before running. The original folder contains, among others:

- `yolov5s.pt`
- `road_lane/vehicle_model.pt`
- `road_lane/yolov5s.pt`
- `road_lane/yolov5s.onnx`
- `road_lane/yolov5s_simplified.onnx`
- `road_lane/lane_model/`

Large model files should be managed separately or with Git LFS rather than committing oversized binary files directly. Review the application's configuration, local paths and external API settings. Do not commit personal credentials, API keys or private route data.

### 5. Run the application

The original project has an application file named `Final.py`. Once its dependencies, model files and settings have been restored, try:

```bash
cd road_lane
python Final.py
```

The correct working directory and hardware requirements will be confirmed after source import and testing.

## Original project structure

The following is a partial inventory of the original project (not yet present in this repository):

```text
Lane-Detection-Tracking-System/
├── road_lane/
│   ├── Final.py
│   ├── requirements.txt
│   ├── detect.py
│   ├── models/
│   ├── lane_model/
│   ├── ultrafastLaneDetector/
│   ├── utils/
│   ├── classify/
│   ├── segment/
│   ├── data/
│   ├── icons/
│   └── videoTest/
├── map.html
└── README.md
```

## Keeping your clone up to date

```bash
git pull origin main
```

## Attribution

This academic project includes third-party computer vision components. Preserve the original upstream license, attribution and notices when importing the source. No new project-wide license has been selected.
