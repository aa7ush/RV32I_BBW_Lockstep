`timescale 1ns / 1ps

module hazard_unit (
    input  wire [4:0] if_id_rs1,
    input  wire [4:0] if_id_rs2,
    input  wire [4:0] id_ex_rd,
    input  wire       id_ex_mem_read,
    input  wire       pc_src_taken, // High when branch/JAL/JALR redirects PC in EX
    output wire       stall_if,
    output wire       stall_id,
    output wire       flush_id,
    output wire       flush_ex
);

    wire load_use_hazard = id_ex_mem_read && (id_ex_rd != 5'd0) &&
                           ((id_ex_rd == if_id_rs1) || (id_ex_rd == if_id_rs2));

    assign stall_if = load_use_hazard;
    assign stall_id = load_use_hazard;
    assign flush_id = pc_src_taken;
    assign flush_ex = load_use_hazard || pc_src_taken;

endmodule