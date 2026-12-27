# Variasi, dinamika Lagrangian, dan kontrol robot

Cakupan konsep mengikuti Marion & Thornton, *Classical Dynamics of Particles and Systems*, edisi ke-5, bab 6–7. Contoh dan prosedur di sini ditulis untuk robotika.

## Ringkasan Intuisi Cepat (Ramah Pemula & Tim)

Kalau belum pernah belajar fisika analitik, pegang 4 analogi ini dulu sebelum masuk rumus:

- **Kalkulus Variasi (`Bab 6`):** cara mencari *kurva/lintasan terbaik* (bukan cuma satu titik maksimum). Di robotika, inilah dasar mencari jalur tercepat/paling hemat energi (**LQR / MPC / trajectory optimization**).
- **Lagrangian (`L = T - U`):** daripada pusing menggambar gaya normal/gesek sendi pakai Newton (`F = ma`), cukup tulis **energi gerak (`T`)** dikurangi **energi posisi (`U`)**. Persamaan gerak semua sendi keluar otomatis.
- **Pengali Lagrange (`λ`):** trik matematika untuk memasukkan aturan fisik (mis. roda tidak selip atau ujung lengan terkunci) sekaligus menghitung besar gaya reaksinya tanpa menebak.
- **Hamiltonian (`H`):** mengubah persamaan gerak jadi pasangan posisi + momentum `(q, p)` — bentuk ini langsung nyambung ke **state-space `ẋ = Ax + Bu`** yang dipakai kontrol modern di atas PID.

**Urutan belajar praktis (biar tidak tenggelam di rumus):**
1. Pahami beda *error-only PID* vs *feedforward gravitasi/inersia* (tahu torsi yang dibutuhkan sebelum error muncul).
2. Latihan satu sendi dulu: **pendulum 1-DOF** pakai `L = T - U` (cocokkan hasilnya dengan Newton).
3. Jalankan `templates/euler_lagrange_robotics.py --self-test` dan lihat bagaimana matriks `M(q), C(q, q̇), G(q)` muncul otomatis untuk lengan 2-DOF.
4. Uji **keseimbangan energi (`H = T + U`)** sebagai detektor bug simulator sebelum percaya hasil simulasi.
5. Baru masuk linearisasi sekitar titik setimbang `(A, B)` lalu lanjut ke [panduan tuning LQR TITAN](lf-lqr-control-theory-and-tuning.md).

## Dari PID ke model-based control

PID mengoreksi tracking error. Model dinamika juga memperkirakan torsi untuk mengangkat payload, mempercepat link, dan melawan coupling antarsendi.
Mulai dari gravity feedforward + feedback. Gunakan computed torque untuk tracking multijoint, LQR untuk stabilisasi lokal, dan MPC untuk prediksi dengan batas state atau aktuator.
Trajectory optimization menghitung referensi dan input yang layak secara offline. MPC menyelesaikan masalah horizon pendek berulang dengan state terbaru.

## Kalkulus variasi dan optimal control

Functional $J[q]$ memberi satu nilai untuk satu lintasan $q(t)$.
Untuk waktu dan posisi ujung tetap, ganggu lintasan dengan $q_\epsilon=q+\epsilon\eta$, dengan $\eta(t_0)=\eta(t_f)=0$.

```math
J[q]=\int_{t_0}^{t_f} f(q,\dot q,t)\,dt,\qquad
\delta J=\left.\frac{d}{d\epsilon}J[q_\epsilon]\right|_{\epsilon=0}.
```

Integrasi parsial memindahkan turunan dari $\dot\eta$ ke $\partial f/\partial\dot q$.
Karena variasi interior bebas, $\delta J=0$ menghasilkan satu persamaan Euler–Lagrange per DOF.

```math
\frac{d}{dt}\frac{\partial f}{\partial\dot q_i}-\frac{\partial f}{\partial q_i}=0.
```

Bila $f$ tak bergantung eksplisit pada waktu, bentuk kedua Beltrami memberi integral pertama.

```math
f-\sum_i\dot q_i\frac{\partial f}{\partial\dot q_i}=\mathrm{konstan}.
```

Untuk constraint holonomik $h_k(q,t)=0$ pada masalah variasi, ekstremalkan integran $f+\sum_k\lambda_k(t)h_k$.
Variasi terhadap $\lambda_k$ mengembalikan constraint. Kondisi stasioner perlu diuji sebelum disimpulkan sebagai minimum.

Dalam optimal control, lintasan state juga wajib memenuhi $\dot x=F(x,u,t)$.
Costate adalah multiplier untuk constraint dinamika dan variasi terhadap $x,u$ memberi kondisi stasioner.
Pada LQR, $F=Ax+Bu$ dan cost $J=\int (x^TQx+u^TRu)\,dt$, dengan $Q\succeq0$ dan $R\succ0$.
Cost mengatur trade-off antara penyimpangan state dan usaha aktuator. MPC menambahkan batas fisik ke masalah optimasi.

## Lagrangian, redaman, dan constraint forces

Pilih $q_i$ yang mendeskripsikan konfigurasi dan nyatakan satuan, arah positif, serta titik nol.
Untuk arm 2R bebas, $q_1$ adalah sudut bahu dari vertikal bawah dan $q_2$ adalah sudut siku relatif terhadap link pertama.
Untuk sistem berkendala, koordinat redundan dapat dipertahankan bersama persamaan constraint.

Prinsip Hamilton memberi $\delta\int L\,dt=0$ untuk sistem konservatif dengan ujung posisi tetap, dengan $L=T-U$.
Masukkan gaya umum $Q_i$ melalui virtual work. Pada sendi revolute yang digerakkan langsung, $Q_i=\tau_i$.
Redaman viscous dapat ditulis sebagai fungsi Rayleigh $\mathcal R=\tfrac12\dot q^TD\dot q$.

```math
\frac{d}{dt}\frac{\partial L}{\partial\dot q_i}-\frac{\partial L}{\partial q_i}
=Q_i-\frac{\partial\mathcal R}{\partial\dot q_i}+(A_c^T\lambda)_i.
```

Untuk no-slip ideal, bentuk constraint kecepatan $A_c(q)\dot q=0$.
Contoh rolling tanpa slip untuk koordinat translasi dan putaran roda adalah $\dot s-r\dot\phi=0$.
Untuk rolling nonholonomik, terapkan Lagrange–d'Alembert dengan virtual displacement $A_c\delta q=0$.
Selesaikan $\ddot q$ dan multiplier $\lambda_k$ bersama $A_c\ddot q+\dot A_c\dot q=0$.
Untuk contact bilateral stasioner, gunakan $A_c=\partial h/\partial q$. Untuk contact unilateral, cek gap, reaksi normal, dan kondisi slip sebelum memilih mode.

## Hamiltonian dan sanity check simulator

Untuk model reguler, momentum $p_i=\partial L/\partial\dot q_i$ memungkinkan pemetaan balik ke $\dot q(q,p,t)$.
Transformasi Legendre memberi $H(q,p,t)=\sum_i p_i\dot q_i-L$. Pada robot rigid dengan $T$ kuadratik di $\dot q$ dan $U=U(q)$, $H=T+U$.

```math
\dot q_i=\frac{\partial H}{\partial p_i},\qquad
\dot p_i=-\frac{\partial H}{\partial q_i}.
```

Dalam phase space $(q,p)$, konfigurasi yang sama bisa dilalui dengan momentum berbeda. Pada pendulum konservatif, level set energi memisahkan osilasi, separatrix, dan rotasi.
Koordinat cyclic memenuhi $\partial L/\partial q_i=0$. Momentum terkait konstan selama gaya umum bersih pada arah itu nol.
Untuk sistem konservatif tanpa dependensi waktu eksplisit, cek invariansi energi. Bila ada torsi dan redaman viscous, cek power balance $\dot H=\dot q^T\tau-\dot q^TD\dot q$ pada model tanpa constraint.
RK4 mendekati lintasan dengan drift numerik. Bandingkan drift pada dua ukuran langkah dan gunakan integrator symplectic yang sesuai bila perilaku energi jangka panjang penting.

## Manipulator form dan parameter CAD

```math
M(q)\ddot q+C(q,\dot q)\dot q+G(q)=\tau,\qquad
M_{ij}=\frac{\partial^2T}{\partial\dot q_i\partial\dot q_j},\quad
G=\nabla_q U.
```

Di sini redaman dan constraint dipisahkan. Template membentuk $C$ dari turunan $M$ dengan konvensi Christoffel, sehingga $C\dot q$ memuat gaya Coriolis dan sentrifugal.
Hitung $T$ dari kecepatan linear CoM dan kecepatan sudut link. Untuk sumbu dunia $+z$ ke atas, gunakan `U = Σ mᵢ g zᵢ`, dengan `zᵢ` ketinggian CoM link.
Ambil massa, CoM, dan tensor inertia tiap link dari [FORGE](https://github.com/triwahyu45/FORGE). Sertakan payload dan gunakan material atau densitas yang sesuai benda aktual.
Catat frame dan titik referensi inertia. Konversi SI, rotasi tensor dengan $R I R^T$, dan gunakan parallel-axis theorem bila memindah titik referensi.
Cek simetri dan positive definiteness $M$ pada model. Dalam simulasi forward dynamics, gunakan linear solve untuk menghitung $\ddot q$.

## Gravity compensation, computed torque, dan LQR

- Gravity compensation menambah $G(q)$ pada output feedback. Di pose statis dengan kecepatan nol, ini mengimbangi torsi gravitasi model.
- Computed torque untuk plant fully actuated memakai $\tau=M(q)v+C(q,\dot q)\dot q+G(q)$. Tambahkan $D\dot q$ bila redaman dimodelkan terpisah.
- Pilih $v=\ddot q_d+K_d(\dot q_d-\dot q)+K_p(q_d-q)$. Dengan model tepat dan torsi cukup, error memenuhi $\ddot e+K_d\dot e+K_pe=0$.
- Untuk LQR, bentuk $x=[q;\dot q]$, lalu cek $F(x_\ast,u_\ast)=0$. Evaluasi Jacobian $A=\partial F/\partial x$ dan $B=\partial F/\partial u$ di titik tersebut, sehingga $\delta\dot x=A\delta x+B\delta u$.
- Pendulum template memakai state $(\theta,\omega)$, input torsi, massa titik $m$, panjang $l$, dan damping $b$. Pada upright $(\pi,0)$ dengan input nol, tanda positif $g/l$ pada $A_{21}$ menunjukkan equilibrium open-loop yang tidak stabil.

```math
A=\begin{bmatrix}0&1\\ g/l&-b/(ml^2)\end{bmatrix},\qquad
B=\begin{bmatrix}0\\1/(ml^2)\end{bmatrix}.
```

Cek rank $[B,AB,\ldots]$ sebelum tuning. Terapkan $u=u_\ast-K\delta x$ dekat equilibrium, diskretkan sesuai periode kontrol untuk LQR diskret, dan uji saturasi.
Lihat [panduan tuning LQR TITAN](lf-lqr-control-theory-and-tuning.md) untuk pemilihan bobot dan evaluasi.

## Jalankan template offline

Gunakan Python 3.10+ dengan SymPy dan NumPy yang sudah tersedia. Template [euler_lagrange_robotics.py](../templates/euler_lagrange_robotics.py) mencetak model pendulum, arm planar, dan Jacobian upright secara simbolik.

`python -B templates/euler_lagrange_robotics.py`

`python -B templates/euler_lagrange_robotics.py --self-test`

Self-test mengecek SPD, drift energi absolut kurang dari $10^{-4}$ J selama 20 detik pada pendulum bebas tanpa redaman, serta rank controllability upright 2.
Untuk animasi, simpan sampel waktu dan $q(t)$ dari simulasi, resample pada FPS target, lalu petakan radian dan arah sendi ke rig di ATELIER.
