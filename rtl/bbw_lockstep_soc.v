`timescale 1ns / 1ps

module bbw_lockstep_soc (
    input  wire        clk,
    input  wire        rst,
    // Dual-Port Instruction Memory (IMEM) Interface (True Independent Fetch)
    output wire [31:0] m_imem_addr,
    input  wire [31:0] m_imem_rdata,
    output wire [31:0] c_imem_addr,
    input  wire [31:0] c_imem_rdata,
    // External Data Memory (DMEM) Interface (non-MMIO RAM region)
    output wire        dmem_mem_read,
    output wire        dmem_mem_write,
    output wire [2:0]  dmem_funct3,
    output wire [31:0] dmem_addr,
    output wire [31:0] dmem_wdata,
    input  wire [31:0] dmem_rdata,
    // Dual Redundant Brake Pedal Sensor Inputs
    input  wire [15:0] sensor_ch_a,
    input  wire [15:0] sensor_ch_b,
    // Physical Actuator & Status Outputs
    output wire [11:0] active_duty_cycle,
    output wire        brake_pwm_out,
    output wire        fault_led_red,
    output wire        healthy_led_blue,
    output wire        mismatch_detected,
    output wire        failsafe_lock,
    output wire [7:0]  recovery_count
);

    // Master Core Signals (cycle t)
    wire [31:0] m_dmem_addr, m_dmem_wdata;
    wire        m_dmem_read, m_dmem_write;
    wire [2:0]  m_dmem_funct3;
    wire [31:0] m_dbg_pc, m_dbg_instr, m_dbg_alu;
    wire        m_wb_valid, m_wb_we;
    wire [4:0]  m_wb_rd;
    wire [31:0] m_wb_pc, m_wb_wdata;

    // Checker Core Signals (cycle t-1 temporally staggered)
    wire [31:0] c_dmem_addr, c_dmem_wdata;
    wire        c_dmem_read, c_dmem_write;
    wire [2:0]  c_dmem_funct3;
    wire [31:0] c_dbg_pc, c_dbg_instr, c_dbg_alu;
    wire        c_wb_valid, c_wb_we;
    wire [4:0]  c_wb_rd;
    wire [31:0] c_wb_pc, c_wb_wdata;

    // Recovery & Lockstep Control Wires
    wire         m_flush_recover, c_flush_recover, restore_en, clear_checker_hist;
    wire [31:0]  recover_pc;
    wire [991:0] shadow_rf_bus;
    wire         verified_valid, verified_we;
    wire [4:0]   verified_rd;
    wire [31:0]  verified_pc, verified_wdata;

    // Address Decode: 0x4000_xxxx -> MMIO Peripheral; else -> External Data RAM
    wire is_mmio_addr = (m_dmem_addr[31:16] == 16'h4000);
    wire [31:0] mmio_rdata;
    wire [31:0] m_bus_rdata = is_mmio_addr ? mmio_rdata : dmem_rdata;

    // 1-Cycle Stagger Buffer for Load Data Bus (MMIO / DMEM)
    reg [31:0] c_bus_rdata_d;
    always @(posedge clk or posedge rst) begin
        if (rst)
            c_bus_rdata_d <= 32'b0;
        else
            c_bus_rdata_d <= m_bus_rdata;
    end

    // MASTER RV32I+PLAUS CORE (Cycle t)
    (* keep_hierarchy = "yes" *)
    riscv_pipelined_top u_core_master (
        .clk(clk), .rst(rst),
        .flush_recover(m_flush_recover), .recover_pc(recover_pc),
        .restore_en(restore_en), .shadow_rf_bus(shadow_rf_bus),
        .imem_addr(m_imem_addr), .imem_rdata(m_imem_rdata),
        .dmem_mem_read(m_dmem_read), .dmem_mem_write(m_dmem_write),
        .dmem_funct3(m_dmem_funct3), .dmem_addr(m_dmem_addr),
        .dmem_wdata(m_dmem_wdata), .dmem_rdata(m_bus_rdata),
        .debug_pc(m_dbg_pc), .debug_instr(m_dbg_instr), .debug_alu_res(m_dbg_alu),
        .wb_commit_valid(m_wb_valid), .wb_commit_pc(m_wb_pc),
        .wb_commit_we(m_wb_we), .wb_commit_rd(m_wb_rd), .wb_commit_wdata(m_wb_wdata)
    );

    // CHECKER RV32I+PLAUS CORE (Cycle t-1 Temporally Staggered)
    (* keep_hierarchy = "yes" *)
    riscv_pipelined_top u_core_checker (
        .clk(clk), .rst(rst),
        .flush_recover(c_flush_recover), .recover_pc(recover_pc),
        .restore_en(restore_en), .shadow_rf_bus(shadow_rf_bus),
        .imem_addr(c_imem_addr), .imem_rdata(c_imem_rdata),
        .dmem_mem_read(c_dmem_read), .dmem_mem_write(c_dmem_write),
        .dmem_funct3(c_dmem_funct3), .dmem_addr(c_dmem_addr),
        .dmem_wdata(c_dmem_wdata), .dmem_rdata(c_bus_rdata_d),
        .debug_pc(c_dbg_pc), .debug_instr(c_dbg_instr), .debug_alu_res(c_dbg_alu),
        .wb_commit_valid(c_wb_valid), .wb_commit_pc(c_wb_pc),
        .wb_commit_we(c_wb_we), .wb_commit_rd(c_wb_rd), .wb_commit_wdata(c_wb_wdata)
    );

    // REAL-TIME DUAL-SIGNATURE LOCKSTEP COMPARATOR
    (* keep_hierarchy = "yes" *)
    lockstep_checker u_lockstep_checker (
        .clk(clk), .rst(rst), .clear_history(clear_checker_hist),
        .m_wb_valid(m_wb_valid), .m_wb_pc(m_wb_pc), .m_wb_we(m_wb_we),
        .m_wb_rd(m_wb_rd), .m_wb_wdata(m_wb_wdata),
        .m_dmem_we(m_dmem_write), .m_dmem_addr(m_dmem_addr), .m_dmem_wdata(m_dmem_wdata),
        .c_wb_valid(c_wb_valid), .c_wb_pc(c_wb_pc), .c_wb_we(c_wb_we),
        .c_wb_rd(c_wb_rd), .c_wb_wdata(c_wb_wdata),
        .c_dmem_we(c_dmem_write), .c_dmem_addr(c_dmem_addr), .c_dmem_wdata(c_dmem_wdata),
        .mismatch_detected(mismatch_detected),
        .verified_commit_valid(verified_valid), .verified_commit_pc(verified_pc),
        .verified_commit_we(verified_we), .verified_commit_rd(verified_rd),
        .verified_commit_wdata(verified_wdata)
    );

    // SHADOW REGISTER CHECKPOINT & 3-CYCLE DETERMINISTIC RECOVERY UNIT
    (* keep_hierarchy = "yes" *)
    recovery_unit u_recovery_unit (
        .clk(clk), .rst(rst),
        .verified_valid(verified_valid), .verified_pc(verified_pc),
        .verified_we(verified_we), .verified_rd(verified_rd), .verified_wdata(verified_wdata),
        .mismatch_detected(mismatch_detected),
        .m_flush_recover(m_flush_recover), .c_flush_recover(c_flush_recover),
        .recover_pc(recover_pc), .restore_en(restore_en),
        .shadow_rf_bus(shadow_rf_bus), .clear_checker_hist(clear_checker_hist),
        .failsafe_lock(failsafe_lock), .recovery_count(recovery_count)
    );

    // LOCKSTEP-GATED MMIO & PWM BRAKE CALIPER ACTUATOR
    (* keep_hierarchy = "yes" *)
    mmio_pwm_actuator u_mmio_pwm (
        .clk(clk), .rst(rst),
        .mem_read(m_dmem_read && is_mmio_addr),
        .mem_write(m_dmem_write && is_mmio_addr),
        .addr(m_dmem_addr), .wdata(m_dmem_wdata), .rdata(mmio_rdata),
        .lockstep_ok(!mismatch_detected && !m_flush_recover),
        .failsafe_lock(failsafe_lock), .recovery_count(recovery_count),
        .sensor_ch_a(sensor_ch_a), .sensor_ch_b(sensor_ch_b),
        .active_duty_cycle(active_duty_cycle),
        .brake_pwm_out(brake_pwm_out),
        .fault_led_red(fault_led_red),
        .healthy_led_blue(healthy_led_blue)
    );

    // External Memory Bus Exports (Gated against lockstep mismatch)
    assign dmem_mem_read  = m_dmem_read && !is_mmio_addr;
    assign dmem_mem_write = m_dmem_write && !is_mmio_addr && !mismatch_detected && !failsafe_lock;
    assign dmem_funct3    = m_dmem_funct3;
    assign dmem_addr      = m_dmem_addr;
    assign dmem_wdata     = m_dmem_wdata;

endmodule