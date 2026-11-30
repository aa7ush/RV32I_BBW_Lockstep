`timescale 1ns / 1ps

module mmio_pwm_actuator (
    input  wire        clk,
    input  wire        rst,
    // Gated Memory Bus from Master Core
    input  wire        mem_read,
    input  wire        mem_write,
    input  wire [31:0] addr,
    input  wire [31:0] wdata,
    output reg  [31:0] rdata,
    // Safety & Lockstep Gates
    input  wire        lockstep_ok,
    input  wire        failsafe_lock,
    input  wire [7:0]  recovery_count,
    // External Dual Pedal Sensor Inputs (12-bit ADC values)
    input  wire [15:0] sensor_ch_a,
    input  wire [15:0] sensor_ch_b,
    // Physical Caliper Actuator Outputs
    output reg  [11:0] active_duty_cycle,
    output wire        brake_pwm_out,
    output wire        fault_led_red,
    output wire        healthy_led_blue
);

    localparam [31:0] ADDR_SENSOR_IN  = 32'h4000_0000;
    localparam [31:0] ADDR_PWM_DUTY   = 32'h4000_0004;
    localparam [31:0] ADDR_SOC_STATUS = 32'h4000_0008;

    reg [11:0] pwm_counter;
    reg        sensor_crit_flag;

    // Latch validated brake duty cycle ONLY when lockstep_ok is asserted
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            active_duty_cycle <= 12'hFFF; // Power-on fail-safe brake engaged
            sensor_crit_flag  <= 1'b0;
        end else if (failsafe_lock) begin
            active_duty_cycle <= 12'hFFF; // Permanent fault -> 100% emergency braking
        end else if (mem_write && lockstep_ok && (addr == ADDR_PWM_DUTY)) begin
            active_duty_cycle <= wdata[11:0];
            sensor_crit_flag  <= wdata[31];
        end
    end

    // MMIO Read Multiplexer
    always @(*) begin
        case (addr)
            ADDR_SENSOR_IN:  rdata = {sensor_ch_b, sensor_ch_a};
            ADDR_PWM_DUTY:   rdata = {sensor_crit_flag, 19'd0, active_duty_cycle};
            ADDR_SOC_STATUS: rdata = {22'd0, failsafe_lock, sensor_crit_flag, recovery_count};
            default:         rdata = 32'b0;
        endcase
    end

    // 12-bit Hardware PWM Generator (~19.3 kHz @ 79.21 MHz core clock)
    always @(posedge clk or posedge rst) begin
        if (rst)
            pwm_counter <= 12'd0;
        else
            pwm_counter <= pwm_counter + 12'd1;
    end

    assign brake_pwm_out    = (pwm_counter < active_duty_cycle) || (active_duty_cycle == 12'hFFF);
    // Matches STM32 hardware LED mapping: Blue LED (PA8) = Healthy, Red LED (PB2) = Fault/Fail-safe
    assign fault_led_red    = failsafe_lock || sensor_crit_flag || !lockstep_ok;
    assign healthy_led_blue = !fault_led_red;

endmodule