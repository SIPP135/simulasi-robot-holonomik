# Tri-Base 3D Kinematics & Control Lab

Platform pembelajaran web 3D interaktif berbasis geometri CAD asli **`Tri base.STEP`** (SolidWorks 2024, 156 komponen B-Rep).

## Parameter Geometri Ekstraksi CAD (`Tri base.STEP`)
- **Jari-jari kontak luar roda omni ($r$)**: `54.50 mm` (`0.0545 m`, *VIP Double-Row 18-Roller Omni Wheel*, $\varnothing 109.0\text{ mm}$)
- **Lengan momen poros roda ke pusat ($L$)**: `199.0541 mm` (`0.1990541 m`)
- **Sudut orientasi ketiga roda ($\alpha_1, \alpha_2, \alpha_3$)**: `[0°, 120°, 240°]` dalam kerangka benda $\{B\}$ ($+x_B$ maju ke puncak Roda 1, $+y_B$ kiri, $+z_B$ atas)
- **Penggerak**: 3× Motor DC Brushed RS-775 + Gearbox 219 + Kopling Kuningan

## Menjalankan Aplikasi
```powershell
npm.cmd start
```
Lalu buka `http://localhost:5173` di peramban web.
