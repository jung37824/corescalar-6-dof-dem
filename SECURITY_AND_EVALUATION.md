# Security Policy & On-Request Encrypted Evaluation Binary Pipeline

To protect pending patent intellectual property and proprietary solver architecture prior to formal patent publication, **CoreScalar Inc.** distributes compiled `CoreScalar DEM Engine (v1.0.0)` binaries strictly through an **on-request, serialized AES-256 encrypted corporate evaluation pipeline**.

---

## 1. Public Repository vs. On-Request Evaluation Package

| Artifact | Public GitHub Repository | Corporate PoC Package (On Request) | Commercial OEM Release |
| :--- | :---: | :---: | :---: |
| Verified Benchmark Data (JSON/CSV) & 300 DPI Charts | Included | Included | Included |
| Frozen 15-Symbol Public C99 ABI Headers (`include/`) | Included | Included | Included |
| C++17 RAII & Python `ctypes` Pure-ABI Wrappers (`bindings/`) | Included | Included | Included |
| Standalone Industrial Integration Examples (`examples/`) | Included | Included | Included |
| Compiled Binary Libraries (`.so` / `.a` / `.dll`) | **Not Hosted** | **Individually Issued (AES-256 Encrypted)** | Unlimited Production Build |
| Proprietary C99 / CUDA Engine Source Code | **Not Hosted** | **Not Disclosed** | Separate Source Escrow / Custom Terms |

---

## 2. Binary Hardening & Evaluation Controls

Every evaluation binary package issued by CoreScalar Inc. enforces strict security and traceability controls:

- **ELF / Binary Hardening:** Compiled with `-fvisibility=hidden` and explicit symbol export maps exposing **strictly 15 public `CS_DEM_1.0` ABI symbols**, Full **GNU_RELRO + BIND_NOW**, `0` dynamic heap symbols (`malloc/calloc/realloc/free`), `0` POSIX file I/O symbols, and `0` `libstdc++` dependencies.
- **Archive Encryption & Integrity:** Delivered as an **AES-256 encrypted `.7z` or `.zip` archive** paired with a cryptographic `SHA256SUMS.txt` checksum manifest.
- **Delivery Mode Options:**
  - `SPLIT_PASSWORD` *(Default for Enterprise / Defense / Aerospace)*: Encrypted binary archive and decryption passphrase are transmitted via separate channels.
  - `ALL_IN_ONE` *(Optional for Rapid Lab PoC)*: Single bundle with extraction and quickstart guide.
- **Memory-Only `license_blob_t` Guardrails (Zero Network / Zero Clock-Tamper I/O):**
  - Expiration window and/or cumulative frame quota and body-count tier bound cryptographically inside the 24-byte `cs_dem_license_blob_t` structure passed to `cs_dem_init()` (zero file system or network phone-home activity).
  - Unique organization serial identifier embedded for auditability and dedicated engineering support.

---

## 3. Standard 2-Week Corporate PoC Workflow

1. **Request Submission:** Email **`k.jung@corescalar.com`** using [`docs/EVALUATION_REQUEST_TEMPLATE.md`](docs/EVALUATION_REQUEST_TEMPLATE.md) with target OS/architecture, desired tier (`Lite` / `Pro` / `MT` / `CUDA`), and corporate contact details.
2. **Encrypted Issuance (1–2 Business Days):** Receive your organization-specific AES-256 encrypted package, `SHA256SUMS.txt`, and split decryption key.
3. **10-Minute Integration Verification:** Drop `libcs_dem_cpu.so` (or `.a`) into `examples/` and build with `cmake` or run `bindings/python/corescalar_dem.py` directly against the binary.
4. **Custom Workload Benchmarking:** Validate `0.0000 mm` non-penetration, reaction wrench accuracy, heap/stack determinism, and throughput on your own industrial scenes (hoppers, rotating drums, regolith/soil beds, or robotics grippers).
5. **Commercial OEM Licensing:** Upon PoC sign-off, transition seamlessly to unlimited commercial libraries (including custom ARM64/Jetson, Windows x64, QNX/VxWorks, or Native NVIDIA CUDA `sm_75/80/86/89/90` builds) with zero code changes on the host side.

---

## 4. Security & Licensing Contact

- **CoreScalar Inc.** *(NVIDIA Inception Program Member)*, Sejong-si, Republic of Korea
- **Email:** `k.jung@corescalar.com`
- **Website:** `https://corescalar.com`
