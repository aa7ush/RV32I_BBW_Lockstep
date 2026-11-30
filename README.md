# Hardware-Level Lockstep 5-Stage Pipelined RV32I SoC for Safety-Critical Brake-by-Wire Systems

A synthesizable, fault-tolerant RISC-V (`RV32I`) System-on-Chip implementing **temporally staggered dual-core lockstep execution**, a **single-cycle custom dual-sensor plausibility instruction (`custom-0` / `PLAUS`)**, **golden shadow register checkpointing**, and **deterministic 3-cycle hardware rollback recovery** for automotive **Brake-by-Wire (BBW)** systems (ISO 26262 ASIL-D design patterns).

---

## 1. Key Architectural Features

* **Temporally Staggered Dual-Core Lockstep (`bbw_lockstep_soc`):**
  * **Master Core** executes at cycle $t$; **Checker Core** executes the identical instruction stream delayed by **1 clock cycle** ($t - 1$) via dual-port instruction fetch and a 1-cycle load-bus stagger buffer to mitigate common-cause transient faults (SEUs/clock glitches).
* **Custom Dual-Sensor Plausibility ISA Extension (`custom-0`, `7'b0001011`):**
  * Executes dual-channel 12-bit pedal position sensor range validation (`[100, 3995]`), cross-channel discrepancy detection ($\vert{}\text{ChA} - \text{ChB}\vert{} \le \Delta_{\max}$), and fail-safe clamping (`12'hFFF`) in **1 clock cycle** inside the EX stage (`bbw_voter_unit.v`).
* **Real-Time Dual-Signature Lockstep Comparator (`lockstep_checker.v`):**
  * Compares buffered Master Write-Back (`we`, `rd`, `wdata`, `pc`) and Store-Bus (`mem_write`, `addr`, `wdata`) signatures bit-for-bit against the staggered Checker Core on every cycle.
  * Hardware-gates all external data memory and MMIO PWM writes whenever a mismatch occurs—corrupted commands never reach the brake caliper actuator.
* **Zero-Overhead Shadow Checkpointing & 3-Cycle Rollback (`recovery_unit.v`):**
  * Continuously snapshots verified architectural registers (`x1`–`x31`) and PC.
  * Upon transient fault detection, executes a deterministic **3-cycle ($53.50\text{ ns}$)** hardware recovery:
    1. **Cycle 1 (`ST_RESTORE_C1`):** Flushes both 5-stage pipelines, restores `recover_pc`, and parallel-loads all 31 shadow registers (`992-bit` bus) in 1 cycle.
    2. **Cycle 2 (`ST_STAGGER_C2`):** Releases Master Core to fetch `recover_pc` while holding Checker Core flushed for 1 cycle to re-establish the 1-cycle temporal stagger.
    3. **Cycle 3 (`ST_NORMAL`):** Releases Checker Core; staggered lockstep execution resumes seamlessly.
  * **Permanent Fault Escalation:** Consecutive mismatch at the same `recover_pc` transitions the FSM to `ST_FAILSAFE`, asserting `failsafe_lock` and permanently clamping the PWM brake actuator to **100% emergency braking (`12'hFFF`)**.

---

## 2. Memory-Mapped I/O (MMIO) Map

| Address | Access | Register Name | Description |
| :--- | :---: | :--- | :--- |
| `0x4000_0000` | `R` | `BBW_SENSOR_IN` | Packed dual 12-bit brake pedal ADC channels: `{sensor_ch_b[15:0], sensor_ch_a[15:0]}` |
| `0x4000_0004` | `R/W` | `BBW_PWM_DUTY` | Lockstep-gated 12-bit brake caliper PWM duty cycle (`[11:0]`) & critical fault flag (`[31]`) |
| `0x4000_0008` | `R` | `BBW_SOC_STATUS` | Telemetry register: `{22'd0, failsafe_lock, sensor_crit_flag, recovery_count[7:0]}` |

---

## 3. Repository Structure

```text
RV32I_BBW_Lockstep/
├── rtl/
│   ├── alu.v                   # 32-bit RV32I ALU with integrated custom-0 PLAUS operation
│   ├── alu_control.v           # ALU & custom-0 operation decoder
│   ├── bbw_lockstep_soc.v      # Top-level temporally staggered dual-core lockstep SoC
│   ├── bbw_voter_unit.v        # Single-cycle 2-sensor cross-plausibility & fail-safe unit
│   ├── control.v               # RV32I + custom-0 main control decoder
│   ├── forwarding_unit.v       # EX/MEM & MEM/WB data hazard forwarding unit
│   ├── hazard_unit.v           # Load-use stall & branch flush controller
│   ├── imm_gen.v               # Immediate generator (I, S, B, U, J formats)
│   ├── lockstep_checker.v      # 1-cycle delayed dual-signature architectural comparator
│   ├── mmio_pwm_actuator.v     # Lockstep-gated MMIO bridge & 12-bit hardware PWM generator
│   ├── recovery_unit.v         # Golden shadow register file & 3-cycle rollback FSM
│   ├── regfile.v               # 32x32 register file with WB->ID bypass & parallel restore
│   └── riscv_pipelined_top.v   # 5-stage pipelined RV32I core with rollback & commit ports
├── tb/
│   ├── tb_lockstep_fault_inj.v # End-to-end SEU fault-injection, rollback & fail-safe testbench
│   └── tb_vote_isa.v           # Custom-0 PLAUS instruction verification testbench
└── vivado/
    ├── lockstep.xdc            # Artix-7 timing constraints (100 MHz target)
    ├── run_lockstep.tcl        # Out-of-context post-route synthesis & implementation script
    └── out/                    # Post-route utilization, timing, and power reports
```

---

## 4. FPGA Post-Route Results (Xilinx Artix-7 `xc7a35tcpg236-1`)

Implemented in **Vivado ML 2026.2** (out-of-context post-route):

| Metric | Single-Core RV32I Baseline | Dual-Core Lockstep BBW SoC | Sub-Module Breakdown |
| :--- | :---: | :---: | :--- |
| **Slice LUTs** | 1,045 (5.02%) | **4,806 (23.11%)** | Cores: `4,470` \| Checker: `122` \| Recovery: `100` \| PWM: `75` |
| **Slice Registers (FFs)** | 595 (1.43%) | **4,568 (10.98%)** | Cores: `3,305` \| Checker: `136` \| Recovery: `1,070` \| PWM: `25` |
| **Custom `PLAUS` Unit** | — | **101 LUTs / core** | 1-cycle dual-sensor cross-plausibility & clamp |
| **Max Clock Frequency ($F_{\max}$)** | 79.21 MHz | **56.07 MHz** | $T_{\text{crit}} = 17.834\text{ ns}$ ($WNS = -7.834\text{ ns}$) |
| **Total On-Chip Power** | 0.105 W | **0.132 W** | `0.064 W` Dynamic + `0.069 W` Device Static |
| **Transient Fault Recovery** | N/A | **3 Cycles (53.50 ns)** | Deterministic hardware rollback + zero actuator glitch |

---

## 5. Running Simulation & Synthesis

### Icarus Verilog Fault-Injection Simulation
```powershell
iverilog -o tb_lockstep.vvp (Get-ChildItem rtl\*.v).FullName tb\tb_lockstep_fault_inj.v
vvp tb_lockstep.vvp
```

### Vivado Post-Route Batch Flow
```powershell
cd vivado
vivado -mode batch -source run_lockstep.tcl
```
