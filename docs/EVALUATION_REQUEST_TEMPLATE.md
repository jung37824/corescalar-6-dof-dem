# Corporate Evaluation Binary Request Template — CoreScalar DEM v1.0.0

Please email the completed form below to **`k.jung@corescalar.com`** with the subject line:  
`[CoreScalar DEM PoC Request] <Your Company / Institution Name>`

---

- **Company / Institution Name:** *(e.g., Acme Robotics / Industrial CAE Systems)*
- **Technical Contact Name & Title:** *(e.g., Jane Kim, Principal Simulation Engineer)*
- **Corporate / Institutional Email:** *(Please use an official organization email address)*
- **Target Application Domain:** *(Battery Powder / Pharma Hopper / Rotating Drum / Heavy Machinery Terramechanics / Lunar Rover / Robotics Gripper Co-Sim / Other)*
- **Target Platform & Toolchain:**
  - Architecture & OS: *(Linux x86_64 / Linux ARM64-Jetson / Windows x64 / Embedded RTOS)*
  - Compiler: *(GCC / Clang / MSVC / NVCC CUDA `sm_XX`)*
  - Host Language / Middleware: *(C99 / C++17 / Python / ROS 2 / Unity / Unreal / MuJoCo)*
- **Requested Product Tiers:**
  - `[ ]` Tier 1 Lite (`libcs_dem_lite`, sub-512 KB static arena, `N <= 512`)
  - `[ ]` Tier 1 Pro (`libcs_dem_cpu`, deterministic FP64 C99)
  - `[ ]` Tier 2A Multi-Thread (`libcs_dem_mt`, deterministic `pthreads`)
  - `[ ]` Tier 2B NVIDIA CUDA (`libcs_dem_cuda`, strict IEEE-754 FP32 + FP64 audit)
- **Expected Scale & Timestep:** *(e.g., `N = 2,000` capsules/clumps, `dt = 1–2 ms`, 100 Hz control loop)*
- **Preferred Delivery Mode:**
  - `[ ]` `SPLIT_PASSWORD` *(AES-256 encrypted archive + separate password channel — recommended)*
  - `[ ]` `ALL_IN_ONE` *(Single bundle for rapid lab testing)*
- **Preferred Archive Format:** `7z` (AES-256) / `zip` (AES-256)
- **Mutual NDA Required Prior to Issuance:** `Yes / No`
- **Additional Technical Notes:** *(Optional)*

---

*Standard corporate evaluation packages are issued within 1–2 business days with SHA-256 checksums and integration support.*
