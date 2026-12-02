# 3D model library

Every 3D model on the board, kept in the repo so the board needs nothing outside it (the same arrangement as
the CellKeeper board's `lib/CellKeeper.3dshapes`). `hw/gen_pcb.py` (`model_file`) points each footprint at its
model here, and `tests/test_models.py` checks that every part has one, that every file here is used, and that this
list names it.

| Model | Parts | Source |
|---|---|---|
| `C_0402_1005Metric.step` | 0402 capacitors (also the RP2354B core caps' small-pad footprint) | KiCad library, `Capacitor_SMD.3dshapes` |
| `C_0603_1608Metric.step` | 0603 capacitors | KiCad library, `Capacitor_SMD.3dshapes` |
| `R_0402_1005Metric.step` | 0402 resistors | KiCad library, `Resistor_SMD.3dshapes` |
| `R_0603_1608Metric.step` | 0603 resistors | KiCad library, `Resistor_SMD.3dshapes` |
| `R_0805_2012Metric.step` | 0805 resistors | KiCad library, `Resistor_SMD.3dshapes` |
| `L_0603_1608Metric.step` | FB1 | KiCad library, `Inductor_SMD.3dshapes` |
| `Fuse_0805_2012Metric.step` | F1, F2 | KiCad library, `Fuse.3dshapes` |
| `SOT-23.step`, `SOT-23-5.step`, `SOT-23-6.step` | SOT-23 parts | KiCad library, `Package_TO_SOT_SMD.3dshapes` |
| `MSOP-8_3x3mm_P0.65mm.step`, `TSSOP-8_3x3mm_P0.65mm.step` | op-amps, range switches | KiCad library, `Package_SO.3dshapes` |
| `LQFP-48_7x7mm_P0.5mm.step` | U2 (AD9288) | KiCad library, `Package_QFP.3dshapes` |
| `D_SOD-323.step` | D6 | KiCad library, `Diode_SMD.3dshapes` |
| `Crystal_SMD_3225-4Pin_3.2x2.5mm.step` | Y1 | KiCad library, `Crystal.3dshapes` |
| `JST_SH_SM06B-SRSS-TB_1x06-1MP_P1.00mm_Horizontal.step` | J3 | KiCad library, `Connector_JST.3dshapes` |
| `RP2354B_QFN80.step` | U1 | CellKeeper board library; built in build123d by its `python_scripts/generate_rp2354b_model.py` |
| `Inductor_2016_AOTA-B201610.step` | L1 | CellKeeper board library; built by its `python_scripts/generate_aota_b201610_inductor_model.py` |
| `gen/SW_Push_Side_SKRTLAE010.step` | SW1–SW4 | `hw/gen_3d.py` (build123d, from the ALPS drawing) |
| `gen/LED_Side_XL3806_3.8x1.0mm.step` | LED1, LED2 | `hw/gen_3d.py` |
| `gen/C_Trimmer_Knowles_JZ100_4.5x3.2mm.step` | trimmers | `hw/gen_3d.py` |
| `gen/Nose_ProbeHolders_R100x3.step` | J5 (three pogo-probe holders) | `hw/gen_3d.py` |
| `gen/LCD_FPC_13P_P0.70mm_Solder.step` | J4 (LCD and flex) | `hw/gen_3d.py` |
| `gen/USB_C_Receptacle_HRO_TYPE-C-31-M-12.step` | J1 | `hw/gen_3d.py` (build123d, from the HRO drawing; KiCad's library has no model for this part) |

To refresh the KiCad models (after adding a part with a standard footprint), run
`python3 hw/tools/localize_models.py`; it copies the model of every KiCad-library footprint on the board. For a part
KiCad has no model for, add a model to `hw/gen_3d.py` and run it. Then regenerate the board (`hw/gen_pcb.py`) so
its footprints point at the new files.
