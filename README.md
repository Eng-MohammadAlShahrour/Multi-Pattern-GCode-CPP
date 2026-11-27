# C++ Multi-Pattern G-Code Generator

> A C++17 tool that decomposes overlapping 2D polygons into Boolean regions, assigns a fill pattern to each region, clips the generated toolpaths, and exports a single G-code file for CNC / 3D-printer visualization.

[![C++17](https://img.shields.io/badge/C%2B%2B-17-blue.svg)](https://en.cppreference.com/w/cpp/17)
[![Clipper2](https://img.shields.io/badge/Clipper2-optional-green.svg)](https://github.com/AngusJohnson/Clipper2)
[![Output](https://img.shields.io/badge/output-G--code-orange.svg)](https://en.wikipedia.org/wiki/G-code)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

## 📸 Preview

Here is a preview of the interactive HTML toolpath viewer:

![Pattern Viewer Preview](docs/images/pattern-viewer-preview.png)

## 📖 What is this project?

**C++ Multi-Pattern G-Code Generator** is a command-line C++17 project for computational geometry and toolpath generation.

It takes multiple overlapping 2D polygons — rectangles, triangles, and arbitrary quadrilaterals — computes all disjoint Boolean regions in a Venn-style decomposition, assigns a different fill pattern to each region, clips every generated line to the correct region boundary, and writes one combined G-code file.

The project supports two build modes:
- **Clipper2 mode** — uses native Clipper2 Boolean operations for exact polygon clipping.
- **Pure C++ fallback mode** — includes a self-contained fallback implementation with no external dependencies.

## ✨ Features

- 🔷 **Polygon Boolean operations** (Intersection, Difference, Union)
- 🧩 **Venn-style region decomposition** (Computes all disjoint regions from overlapping shapes)
- 🎛 **Multiple fill patterns**
  - Rectilinear fill at arbitrary rotation
  - Honeycomb / hexagonal grid fill
  - Archimedean spiral fill
  - No-fill regions
- ✂️ **Region-aware line clipping** (Clips open line segments against polygon boundaries)
- 🧠 **Dual-mode architecture** (Native Clipper2 path or zero-dependency fallback)
- 🖨 **G-code output** (Standard CNC/3D printer commands with Z-hop travel moves)
- 🌐 **Interactive HTML viewer** (Lightweight browser-based preview for generated patterns)

## 📁 Project Structure

```text
cpp-multi-pattern-gcode/
├── src/
│   └── pattern_generator.cpp
├── viewer/
│   └── toolpath_viewer.html
├── samples/
│   └── sample_toolpaths.gcode
├── docs/
│   └── images/
│       └── pattern-viewer-preview.png
├── .gitignore
├── LICENSE
└── README.md
🚀 Quick Start
Prerequisites
C++17 compiler: g++, clang++, or MSVC

Optional: Clipper2 library

Optional: Web browser for the HTML viewer

Build without Clipper2 (standalone fallback)
bash
g++ -std=c++17 -O2 src/pattern_generator.cpp -o multi_pattern_gcode
Build with Clipper2
bash
g++ -std=c++17 -O2 -DUSE_CLIPPER2 \
  -I/path/to/Clipper2/CPP/Clipper2Lib/include \
  src/pattern_generator.cpp \
  /path/to/Clipper2/CPP/build/Clipper2Lib/libClipper2.a \
  -o multi_pattern_gcode
Run
bash
./multi_pattern_gcode
The program writes output/patterns.gcode. You can open viewer/toolpath_viewer.html in any modern browser to view the generated patterns interactively.

🔧 Configuration
Core parameters are defined in src/pattern_generator.cpp:

cpp
const double SPACING = 1.5;    // mm — line / cell spacing
const double FEED    = 1200.0; // mm/min — cutting feed
const double TRAVEL  = 3000.0; // mm/min — rapid travel
const double Z_CUT   = 0.0;    // Z height while cutting
const double Z_HOP   = 1.0;    // Z height while hopping
🧠 Design Decisions
Dual-mode Clipper2 / pure C++: Clipper2 provides robust exact Boolean operations. The fallback keeps the project buildable without external dependencies.

Coordinate scaling: Input millimetre values are scaled by 1000 for Clipper2's integer arithmetic (1 μm resolution).

Z-hop in G-code: Lifts the tool between disconnected segments to avoid dragging during rapid travel.

🤝 Contributing
Contributions are welcome. Feel free to fork the repository, open issues, or submit pull requests.

📄 License
MIT © 2026 Mohammad Al-Shahrour