# VitaVU

Clean-room MIT **PlayStation 2 Vector Unit (VU0 / VU1) & VIF0 / VIF1 ARMv7 NEON Engine + Static Microcode Lifter** for PS Vita ports and static recompilations (`VitaEE` / `VitaGS`).

Part of **VitaSuite** (`vita-suite`).

## Architecture

| Component | Purpose |
|---|---|
| `src/vvu_exec.c` | ARMv7 NEON (`float32x4_t`) dual-issue 64-bit VLIW VU0/VU1 execution engine with exact simultaneous Upper/Lower read-before-write semantics, 1-cycle branch delay slots, `E`-bit termination, `I`-bit float immediates, `CLIPw.xyz` 24-bit shift register, `EFU`, `XGKICK` (GIF Path 1 callback), and COP2 macro-mode entry points. |
| `src/vvu_vif.c` | Streaming VIF0/VIF1 packet parser supporting `STCYCL` (skipping & filling writes), `BASE`/`OFFSET`/`TOP`/`TOPS` double-buffering, `ITOP`, `STMOD` (offset/diff), `STMASK`/`STROW`/`STCOL`, `MPG`, `DIRECT`/`DIRECTHL` (GIF Path 2), `MSCAL`/`MSCALF`/`MSCNT`, and all `UNPACK` formats (`S_32`..`V4_5`). |
| `tools/vvu_recomp.py` | Clean-room VU0/VU1 64-bit VLIW → C11/C++17 ARMv7 NEON static lifter + Python VLIW assembler helpers. Lifts VU1 microprograms to AOT functions registered by FNV-1a MicroMem hash (`vvu_register_aot`) with bit-exact parity against the interpreter. |

## Build & Test

### Host Unit Tests + AOT Lifter Parity (ASan + UBSan)
```bash
cmake -S . -B build-host -DVITAVU_HOST_ONLY=ON -DVITAVU_BUILD_TESTS=ON \
  -DCMAKE_C_FLAGS="-O1 -g -fsanitize=address,undefined" \
  -DCMAKE_EXE_LINKER_FLAGS="-fsanitize=address,undefined"
cmake --build build-host -j
ctest --test-dir build-host --output-on-failure
```

### PS Vita (VitaSDK)
```bash
cmake -S . -B build-vita -DCMAKE_BUILD_TYPE=Release
cmake --build build-vita -j
cmake --install build-vita --prefix "$VITASDK/arm-vita-eabi"
```

## License

MIT — see [LICENSE](LICENSE).
