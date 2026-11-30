`timescale 1ns / 1ps

module lockstep_checker (
    input  wire        clk,
    input  wire        rst,
    input  wire        clear_history,
    // Master Core (cycle t) Commit & Store Signals
    input  wire        m_wb_valid,
    input  wire [31:0] m_wb_pc,
    input  wire        m_wb_we,
    input  wire [4:0]  m_wb_rd,
    input  wire [31:0] m_wb_wdata,
    input  wire        m_dmem_we,
    input  wire [31:0] m_dmem_addr,
    input  wire [31:0] m_dmem_wdata,
    // Checker Core (cycle t-1 staggered) Commit & Store Signals
    input  wire        c_wb_valid,
    input  wire [31:0] c_wb_pc,
    input  wire        c_wb_we,
    input  wire [4:0]  c_wb_rd,
    input  wire [31:0] c_wb_wdata,
    input  wire        c_dmem_we,
    input  wire [31:0] c_dmem_addr,
    input  wire [31:0] c_dmem_wdata,
    // Verified Outputs & Fault Flag
    output wire        mismatch_detected,
    output wire        verified_commit_valid,
    output wire [31:0] verified_commit_pc,
    output wire        verified_commit_we,
    output wire [4:0]  verified_commit_rd,
    output wire [31:0] verified_commit_wdata
);

    // 1-cycle delay buffer aligning Master (t) with Staggered Checker (t-1)
    reg        m_wb_valid_d, m_wb_we_d, m_dmem_we_d;
    reg [4:0]  m_wb_rd_d;
    reg [31:0] m_wb_pc_d, m_wb_wdata_d, m_dmem_addr_d, m_dmem_wdata_d;

    always @(posedge clk or posedge rst) begin
        if (rst || clear_history) begin
            m_wb_valid_d  <= 1'b0;
            m_wb_we_d     <= 1'b0;
            m_dmem_we_d   <= 1'b0;
            m_wb_rd_d     <= 5'd0;
            m_wb_pc_d     <= 32'b0;
            m_wb_wdata_d  <= 32'b0;
            m_dmem_addr_d <= 32'b0;
            m_dmem_wdata_d<= 32'b0;
        end else begin
            m_wb_valid_d  <= m_wb_valid;
            m_wb_we_d     <= m_wb_we;
            m_dmem_we_d   <= m_dmem_we;
            m_wb_rd_d     <= m_wb_rd;
            m_wb_pc_d     <= m_wb_pc;
            m_wb_wdata_d  <= m_wb_wdata;
            m_dmem_addr_d <= m_dmem_addr;
            m_dmem_wdata_d<= m_dmem_wdata;
        end
    end

    // Bit-exact architectural signature comparisons
    wire valid_mismatch = (m_wb_valid_d !== c_wb_valid);
    wire pc_mismatch    = m_wb_valid_d && (m_wb_pc_d !== c_wb_pc);
    wire wb_ctrl_diff   = (m_wb_we_d !== c_wb_we) || (m_wb_we_d && (m_wb_rd_d !== c_wb_rd));
    wire wb_data_diff   = m_wb_we_d && (m_wb_rd_d != 5'd0) && (m_wb_wdata_d !== c_wb_wdata);
    wire store_diff     = (m_dmem_we_d !== c_dmem_we) ||
                          (m_dmem_we_d && ((m_dmem_addr_d !== c_dmem_addr) || (m_dmem_wdata_d !== c_dmem_wdata)));

    assign mismatch_detected = !clear_history &&
                               (valid_mismatch || pc_mismatch || wb_ctrl_diff || wb_data_diff || store_diff);

    // Verified commit stream (only asserted when both cores agree bit-for-bit)
    assign verified_commit_valid = c_wb_valid && !mismatch_detected;
    assign verified_commit_pc    = c_wb_pc;
    assign verified_commit_we    = c_wb_we && !mismatch_detected;
    assign verified_commit_rd    = c_wb_rd;
    assign verified_commit_wdata = c_wb_wdata;

endmodule