# LiDAR Direct Georeferencing

A Python application for the direct georeferencing of mobile LiDAR point clouds using integrated GPS/INS navigation data. The project transforms raw LiDAR scanner coordinates into a global reference system by applying sensor calibration, lever-arm correction, and orientation parameters derived from GPS/INS measurements.

---

## Features

- 🛰️ Direct georeferencing of mobile LiDAR point clouds
- 📍 Integration of GPS and INS trajectory data
- 🔄 Coordinate transformation using rotation matrices
- 📐 Lever-arm correction between GPS/INS and LiDAR sensors
- ☁️ Batch processing of multiple LiDAR scan files
- 📊 Point cloud statistics and quality assessment
- 🌈 Interactive 3D visualization with Open3D
- 📈 Alternative visualization using Matplotlib

---

## Workflow

```text
GPS/INS Trajectory
        │
        ▼
LiDAR Scan Files
        │
        ▼
Sensor Calibration
        │
        ▼
Rotation Matrices
(Roll • Pitch • Yaw)
        │
        ▼
Lever-arm Correction
        │
        ▼
Coordinate Transformation
        │
        ▼
Georeferenced Point Cloud
        │
        ▼
3D Visualization
```

---

## Project Structure

```text
lidar-direct-georeferencing/
│── data/
│   ├── gps/
│   └── lidar/
│
│── output/
│── visualization/
│── main.py
│── README.md
│── requirements.txt
```

---

## Technologies

- Python 3
- NumPy
- Open3D
- Matplotlib
- mpl_toolkits.mplot3d

---

## Mathematical Model

Each LiDAR point is transformed from the local scanner coordinate system into a global coordinate system using:

- GPS position
- INS orientation (Roll, Pitch, Yaw)
- Scanner calibration matrix
- Lever-arm offset

The transformation can be expressed as:

```text
Pglobal = GPSposition + RGPS × (Rscanner × Pscanner + LeverArm)
```

where:

- **Pscanner** = point measured by the LiDAR scanner
- **Rscanner** = scanner calibration matrix
- **LeverArm** = offset between GPS/INS and LiDAR sensors
- **RGPS** = rotation matrix derived from Roll, Pitch, and Yaw
- **GPSposition** = global GPS coordinates

---

## Input Data

### GPS/INS Data

The trajectory file contains:

- X, Y, Z coordinates
- Roll
- Pitch
- Yaw
- Profile identifiers

### LiDAR Data

Supported format:

- `.xyz`

Each point cloud contains:

- Profile ID
- X coordinate
- Y coordinate
- Z coordinate

---

## Outputs

The application generates:

- Georeferenced LiDAR point cloud
- Global XYZ coordinates
- Point cloud statistics
- Interactive 3D visualization
- Altitude-based color mapping

---

## Visualization

### Open3D

- Interactive navigation
- High-performance rendering
- Zoom, pan, and rotation
- Colorized point cloud

### Matplotlib

- 3D scatter plot
- Altitude color scale
- Lightweight visualization

---

## Installation

Clone the repository:

```bash
git clone https://github.com/your-username/lidar-direct-georeferencing.git
cd lidar-direct-georeferencing
```

Install the required dependencies:

```bash
pip install -r requirements.txt
```

---

## Usage

Run the application:

```bash
python main.py
```

The program will:

1. Load the GPS/INS trajectory.
2. Import the LiDAR scan files.
3. Apply direct georeferencing.
4. Compute the global coordinates.
5. Display processing statistics.
6. Visualize the georeferenced point cloud.

---

## Applications

- Mobile Mapping Systems (MMS)
- LiDAR surveying
- Topographic mapping
- 3D city modeling
- Digital Twin generation
- Infrastructure inspection
- Transportation engineering
- Geospatial data processing

---

## Future Improvements

- Support for LAS/LAZ files
- Point cloud export (PLY, LAS, LAZ)
- Parallel processing for large datasets
- Trajectory interpolation
- Noise filtering
- GUI application
- CloudCompare integration

---

## License

This project is licensed under the MIT License.

---

## Author

Developed as a Python project for the direct georeferencing of mobile LiDAR point clouds using integrated GPS/INS navigation data, sensor calibration, and 3D visualization tools.
