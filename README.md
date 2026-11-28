# Rusted Physics

Interactive 2D mechanics problem drawing and simulation studio in Rust for school physics.

Repository: [github.com/polychroms/rusted-physics](https://github.com/polychroms/rusted-physics)

## Features

- **Drawing Tools**: Boxes/blocks (`B`), Balls (`C`), Inclined Planes/Ramps with live angle (`R`), Fixed Walls/Floors (`W`), Fixed & Movable Pulleys (`P`), Helical Springs/Resorts (`S`), Inextensible Cables routed over pulleys (`L`), Rigid Rods (`D`), Pin/Hinge Joints (`H`), and Applied Force Vectors (`F`).
- **School-Grade Physics (`f64` Sub-stepped XPBD)**:
  - Coulomb static and kinetic friction ($\mu_s$, $\mu_k$) with zero creep on inclined planes.
  - Exact tangent-arc-tangent inextensible cable geometry over fixed and movable pulleys (Atwood machines, 2:1 mechanical advantage, inclined planes + pulleys).
  - Hooke's law springs ($F_e = -k \Delta x - c \dot{x}$) and elastic cords.
  - Rigid rods, hinge pins, and elastic collisions (restitution $e$).
- **Free-Body Diagrams & Graphs**: Live color-coded force arrows ($\vec{G}, \vec{N}, \vec{F}_f, \vec{T}, \vec{F}_e, \vec{F}, \vec{R}$), velocity/acceleration vectors, trajectory trails, system energy readout, and collapsible live $x(t), y(t), v(t), a(t), E(t)$ graphs.
- **Built-in School Problem Presets** + JSON Save/Load + Undo/Redo.
- **GitHub Auto-Updater**: Checks `polychroms/rusted-physics` releases on startup and supports one-click download, atomic AppImage/binary replacement, and restart.

## Build & Package

```bash
cargo test
./packaging/build-appimage.sh
./dist/Rusted_Physics-0.2.1-x86_64.AppImage
```
