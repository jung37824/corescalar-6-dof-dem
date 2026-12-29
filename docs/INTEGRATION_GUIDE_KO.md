# CoreScalar DEM Engine v1.0.0 — 상용 OEM 통합 가이드 (KR)

본 문서는 요청 시 발급되는 **CoreScalar DEM Engine (`cs_dem` v1.0.0)** 암호화 평가판 또는 상용 바이너리를 C99, C++17, Python, CMake, ROS 2, Unity 및 MuJoCo 호스트 소프트웨어에 통합하는 표준 절차를 안내합니다.

---

## 1. 공개 헤더 구성 (`include/`)

| 헤더 파일 | 역할 |
| :--- | :--- |
| `include/cs_dem.h` | 동결된 15개 공개 C99 ABI (`CS_DEM_1.0`), 구조체·열거형·오류 코드·진단 API |
| `include/cs_dem_presets.h` | 5대 산업 프리셋 (`HOPPER_POWDER`, `ROTATING_DRUM`, `EXCAVATOR_SOIL`, `ROVER_REGOLITH`, `ROBOT_GRIPPER`) |
| `include/cs_dem_cosim_bridge.h` | ROS 2 · MuJoCo · Unity · ESKF 제로카피 코시뮬레이션 어댑터 및 Stale-Hold 폭주 차단 가드 |

---

## 2. 15-심볼 C99 Zero-Heap 호출 수명주기

1. **설정 초기화:** `cs_dem_default_config()` 또는 `cs_dem_apply_preset()` 호출 후 `max_bodies`, `max_boundaries`, `max_pairs`, `d_hat_m`, `backend`를 지정합니다.
2. **정적 아레나 할당 (64바이트 정렬):** `cs_dem_workspace_size(&cfg)`로 정확한 바이트 크기를 조회한 뒤 호출자가 소유한 64바이트 정렬 정적 버퍼를 `cs_dem_init(arena, bytes, &cfg, license_opt, &ctx)`에 전달합니다. 엔진 내부에서 `malloc`/`free`는 0회 호출됩니다.
3. **장면 등록:** `cs_dem_set_material_pair()`(최대 16×16 재질 쌍), `cs_dem_set_field()`, `cs_dem_set_bodies()`(원자적 2-Pass 검증), `cs_dem_set_boundaries()`를 호출합니다.
4. **프레임 적분 및 반력·감사 조회:**
   - `cs_dem_step_frame(ctx, &state_soa, dt_frame_s, substeps, wrenches_opt, stats_opt)`
   - `cs_dem_audit_clearance(ctx, &state_soa, &min_body_gap_m, &min_bdry_gap_m)` (독립 FP64 비관통 감사)
   - `cs_dem_get_diagnostics(ctx, &diag)` / `cs_dem_reset(ctx)` (결정론 리플레이 초기화)

---

## 3. CMake 외부 바이너리 링크 (평가판 / 상용 SDK)

발급받은 AES-256 암호화 패키지를 복호화(예: `sdk_lib/`)한 뒤 `examples/CMakeLists.txt`로 독립 예제 3종을 즉시 빌드·실행할 수 있습니다.

```bash
cmake -S examples -B build_examples \
  -DCS_DEM_INCLUDE_DIR=$(pwd)/include \
  -DCS_DEM_LIB_PATH=$(pwd)/sdk_lib/libcs_dem_cpu.so
cmake --build build_examples -j
./build_examples/ex01_hopper_discharge
./build_examples/ex02_rotating_drum
./build_examples/ex03_gripper_cosim
```

*(정적 라이브러리 `.a` 링크 시 `-DCS_DEM_LIB_PATH=/path/to/libcs_dem_pro.a`만 변경하면 동일하게 동작합니다.)*

---

## 4. C++17 RAII 0-Heap 래퍼 & Python `ctypes` 바인딩

- **C++17 (`bindings/cpp/cs_dem_raii.hpp`):** `StaticArena<Bytes>`와 `StaticState<N>`를 제공하며 `noexcept`·예외 프리·전역 `operator new`/`delete` 0회 호출·C99 비트-정확 일치를 검증했습니다.
- **Python 3 (`bindings/python/corescalar_dem.py`):** 순수 표준 라이브러리 `ctypes`만으로 4종 공유 라이브러리(`cpu` / `lite` / `mt` / `cuda_emu`)와 11개 ABI 구조체·15개 심볼을 완전 바인딩합니다(NumPy 설치 시 제로카피 뷰 지원).

---

## 5. 코시뮬레이션 및 운용 권장 사항

- **이동 경계 속도 주입:** 로봇 그리퍼 죠, 굴착 버킷, 회전 드럼 등 이동 경계는 매 프레임 `pos`/`quat`와 함께 `vel`/`omega`를 반드시 갱신해야 마찰 전달이 정확합니다.
- **Stale-Hold 폭주 방지:** ROS 2 / Unity / HIL 통신 지연 시 `cs_dem_bridge_apply_stale_guard()`를 통해 경계 속도를 0으로 안전 잠금합니다(`0.0000 mm` 폭주 방지 검증).
- **권장 적용 영역:** 산업용 분체·과립(`e <= 0.5`), 다분산 고질량비 적층, 습윤 점착 분체, 원뿔 호퍼·회전 드럼, 대스텝(`0.5~2.5 ms`) 로봇 파지·굴착 코시뮬레이션에 최적화되어 있습니다.
