`timescale 1ns / 1ps

module tb_lockstep_fault_inj;

    reg         clk;
    reg         rst;
    wire [31:0] m_imem_addr;
    wire [31:0] c_imem_addr;
    wire        dmem_mem_read;
    wire        dmem_mem_write;
    wire [2:0]  dmem_funct3;
    wire [31:0] dmem_addr;
    wire [31:0] dmem_wdata;
    reg  [15:0] sensor_ch_a;
    reg  [15:0] sensor_ch_b;

    wire [11:0] active_duty_cycle;
    wire        brake_pwm_out;
    wire        fault_led_red;
    wire        healthy_led_blue;
    wire        mismatch_detected;
    wire        failsafe_lock;
    wire [7:0]  recovery_count;

    // Dual-port IMEM read for Master and Checker cores
    reg  [31:0] imem [0:63];
    wire [31:0] m_imem_rdata = imem[m_imem_addr[7:2]];
    wire [31:0] c_imem_rdata = imem[c_imem_addr[7:2]];

    bbw_lockstep_soc dut (
        .clk(clk),
        .rst(rst),
        .m_imem_addr(m_imem_addr),
        .m_imem_rdata(m_imem_rdata),
        .c_imem_addr(c_imem_addr),
        .c_imem_rdata(c_imem_rdata),
        .dmem_mem_read(dmem_mem_read),
        .dmem_mem_write(dmem_mem_write),
        .dmem_funct3(dmem_funct3),
        .dmem_addr(dmem_addr),
        .dmem_wdata(dmem_wdata),
        .dmem_rdata(32'b0),
        .sensor_ch_a(sensor_ch_a),
        .sensor_ch_b(sensor_ch_b),
        .active_duty_cycle(active_duty_cycle),
        .brake_pwm_out(brake_pwm_out),
        .fault_led_red(fault_led_red),
        .healthy_led_blue(healthy_led_blue),
        .mismatch_detected(mismatch_detected),
        .failsafe_lock(failsafe_lock),
        .recovery_count(recovery_count)
    );

    always #5 clk = ~clk;

    function [31:0] enc_lui(input [4:0] rd, input [19:0] imm20);
        enc_lui = {imm20, rd, 7'b0110111};
    endfunction

    function [31:0] enc_addi(input [4:0] rd, input [4:0] rs1, input [11:0] imm12);
        enc_addi = {imm12, rs1, 3'b000, rd, 7'b0010011};
    endfunction

    function [31:0] enc_lw(input [4:0] rd, input [4:0] rs1, input [11:0] imm12);
        enc_lw = {imm12, rs1, 3'b010, rd, 7'b0000011};
    endfunction

    function [31:0] enc_sw(input [4:0] rs2, input [4:0] rs1, input [11:0] imm12);
        enc_sw = {imm12[11:5], rs2, rs1, 3'b010, imm12[4:0], 7'b0100011};
    endfunction

    function [31:0] enc_plaus2(input [4:0] rd, input [4:0] rs1, input [4:0] rs2);
        enc_plaus2 = {7'b0000001, rs2, rs1, 3'b000, rd, 7'b0001011};
    endfunction

    function [31:0] enc_jal(input [4:0] rd, input signed [20:0] offset);
        enc_jal = {offset[20], offset[10:1], offset[11], offset[19:12], rd, 7'b1101111};
    endfunction

    integer i, cycle_cnt, inj_cycle, rec_done_cycle;
    reg seen_mismatch;

    initial begin
        cycle_cnt = 0;
        forever @(posedge clk) cycle_cnt = cycle_cnt + 1;
    end

    // Sticky monitor capturing the exact 1-cycle mismatch pulse
    always @(posedge clk or posedge rst) begin
        if (rst)
            seen_mismatch <= 1'b0;
        else if (mismatch_detected)
            seen_mismatch <= 1'b1;
    end

    // Global watchdog so simulation never hangs
    initial begin
        #5000;
        $display("TIMEOUT at cycle %0d | state=%b | mismatch=%b | failsafe=%b | duty=0x%03h",
                 cycle_cnt, dut.u_recovery_unit.state, mismatch_detected, failsafe_lock, active_duty_cycle);
        $finish;
    end

    initial begin
        $dumpfile("lockstep_fault_inj.vcd");
        $dumpvars(0, tb_lockstep_fault_inj);

        clk         = 0;
        rst         = 1;
        sensor_ch_a = 16'd1200;
        sensor_ch_b = 16'd1208;

        for (i = 0; i < 64; i = i + 1)
            imem[i] = 32'h0000_0013;

        // 0x00: LUI   x1, 0x40000
        // 0x04: ADDI  x2, x0, 25
        // 0x08: LW    x3, 0(x1)
        // 0x0C: NOP
        // 0x10: PLAUS x4, x3, x2
        // 0x14: SW    x4, 4(x1)
        // 0x18: JAL   x0, -16  (jumps to 0x18 - 16 = 0x08)
        imem[0] = enc_lui(5'd1, 20'h40000);
        imem[1] = enc_addi(5'd2, 5'd0, 12'd25);
        imem[2] = enc_lw(5'd3, 5'd1, 12'd0);
        imem[3] = 32'h0000_0013;
        imem[4] = enc_plaus2(5'd4, 5'd3, 5'd2);
        imem[5] = enc_sw(5'd4, 5'd1, 12'd4);
        imem[6] = enc_jal(5'd0, -21'sd16);

        #22;
        rst = 0;

        // ---------------------------------------------------------------------
        // PHASE 1: Normal Staggered Lockstep
        // ---------------------------------------------------------------------
        #200;
        $display("\n=== PHASE 1: NORMAL STAGGERED LOCKSTEP ===");
        $display("Duty Cycle = %0d (Expected 1204) | Blue LED = %b | Red LED = %b | Recoveries = %0d",
                 active_duty_cycle, healthy_led_blue, fault_led_red, recovery_count);
        if (active_duty_cycle !== 12'd1204 || healthy_led_blue !== 1'b1 || fault_led_red !== 1'b0) begin
            $display("FAIL Phase 1: Normal lockstep actuator output incorrect!");
            $finish;
        end

        // ---------------------------------------------------------------------
        // PHASE 2: Transient SEU Bit-Flip on Master EX/MEM Pipeline Register
        // ---------------------------------------------------------------------
        sensor_ch_a = 16'd1400;
        sensor_ch_b = 16'd1404;
        #40;

        // Wait for PLAUS result (rd == x4) to sit in Master EX/MEM stage
        @(posedge clk);
        while (!(dut.u_core_master.ex_mem_reg_write && dut.u_core_master.ex_mem_rd == 5'd4))
            @(posedge clk);

        #1;
        seen_mismatch = 1'b0;
        inj_cycle = cycle_cnt;
        force dut.u_core_master.ex_mem_alu_res = 32'h0000_0055; // Corrupted brake command!
        @(posedge clk); // Master WB latches 0x55 into mem_wb_alu_res
        #1;
        release dut.u_core_master.ex_mem_alu_res;

        // Wait up to 3 cycles for comparator & recovery FSM to trigger
        repeat (3) @(posedge clk);
        #1;

        $display("\n=== PHASE 2: TRANSIENT SEU FAULT INJECTION ===");
        $display("[Cycle %0d] SEU Mismatch Caught = %b | Active Duty = %0d (0x055 blocked)",
                 cycle_cnt, seen_mismatch, active_duty_cycle);

        if (!seen_mismatch || active_duty_cycle === 12'h055) begin
            $display("FAIL Phase 2: Mismatch not caught or corrupted duty leaked!");
            $finish;
        end

        // Wait until FSM returns to ST_NORMAL (2'b00)
        while (dut.u_recovery_unit.state !== 2'b00)
            @(posedge clk);
        rec_done_cycle = cycle_cnt;
        $display("[Cycle %0d] Shadow Checkpoint Restored & Stagger Resumed! Total Rollback Latency = %0d cycles | recovery_count = %0d",
                 rec_done_cycle, (rec_done_cycle - inj_cycle - 1), recovery_count);

        #200;
        $display("Post-Recovery Validated Duty Cycle = %0d (Expected 1402)", active_duty_cycle);
        if (active_duty_cycle !== 12'd1402 || recovery_count !== 8'd1) begin
            $display("FAIL Phase 2: Post-recovery re-execution did not converge to 1402!");
            $finish;
        end

        // ---------------------------------------------------------------------
        // PHASE 3: Dual-Sensor Plausibility Discrepancy -> Hardware Fail-Safe
        // ---------------------------------------------------------------------
        sensor_ch_a = 16'd1000;
        sensor_ch_b = 16'd1500;
        #200;
        $display("\n=== PHASE 3: DUAL-SENSOR DISCREPANCY FAIL-SAFE ===");
        $display("Duty Cycle = 0x%03h (Expected 0xFFF) | Red LED = %b | Blue LED = %b",
                 active_duty_cycle, fault_led_red, healthy_led_blue);
        if (active_duty_cycle !== 12'hFFF || fault_led_red !== 1'b1) begin
            $display("FAIL Phase 3: Sensor discrepancy did not trigger fail-safe full braking!");
            $finish;
        end

        // ---------------------------------------------------------------------
        // PHASE 4: Permanent Core Fault Escalation -> Permanent Fail-Safe Lock
        // ---------------------------------------------------------------------
        sensor_ch_a = 16'd800;
        sensor_ch_b = 16'd804;
        #100;
        force dut.u_core_master.ex_mem_alu_res = 32'hDEAD_BEEF;
        #250;
        release dut.u_core_master.ex_mem_alu_res;

        $display("\n=== PHASE 4: PERMANENT CORE FAULT ESCALATION ===");
        $display("failsafe_lock = %b | Duty Cycle = 0x%03h | Red LED = %b | Total Recoveries = %0d",
                 failsafe_lock, active_duty_cycle, fault_led_red, recovery_count);
        if (failsafe_lock !== 1'b1 || active_duty_cycle !== 12'hFFF || fault_led_red !== 1'b1) begin
            $display("FAIL Phase 4: Permanent fault did not latch failsafe_lock!");
            $finish;
        end

        $display("\n======================================================================");
        $display("ALL 4 LOCKSTEP, RECOVERY & FAIL-SAFE PHASES PASSED SUCCESSFULLY!");
        $display("======================================================================\n");
        $finish;
    end

endmodule