//==============================================================================
// Module: mrv32_regfile_latch
//------------------------------------------------------------------------------
// Description:
//   The register file of mrv32_rf.sv made of latches, which are smaller than flip-flops.
//
//   Each register has its own clock gate. When an instruction enters WB, the gate of its
//   destination opens for the first half of that cycle, and the latches follow the result.
//   The result comes from the registers in front of WB, so it stays put for the whole cycle
//   and no copy of it is needed. That is why this module needs to know one cycle early
//   (`next_*`) what WB is going to write.
//
//   The new value shows up during the WB cycle, not after it. Nothing depends on that: ID
//   takes a value that is in WB from there (see mrv32_hzdu).
//==============================================================================

module mrv32_regfile_latch (
    input  logic        clk,
    input  logic        rst_n,
    input  logic [4:0]  rs1_addr,
    input  logic [4:0]  rs2_addr,
    input  logic        next_wen,   // WB writes a register in the next cycle ...
    input  logic [4:0]  next_addr,  // ... this one
    input  logic [31:0] rd_data,    // result in WB
    output logic [31:0] rs1_data,
    output logic [31:0] rs2_data
);

logic [31:0] registers [0:30]; // x1 - x31; x0 is hardwired to 0

always_comb begin
    rs1_data = (rs1_addr == 5'b00000) ? 32'b0 : registers[rs1_addr - 1];
    rs2_data = (rs2_addr == 5'b00000) ? 32'b0 : registers[rs2_addr - 1];
end

for (genvar i = 0; i < 31; i++) begin : gen_reg
    logic gclk;
    mrv32_clock_gate gate(.clk(clk), .en(next_wen && next_addr == 5'(i + 1)), .gclk(gclk));
    mrv32_latch #(.WIDTH(32)) bits(.rst_n(rst_n), .en(gclk), .d(rd_data), .q(registers[i]));
end

endmodule
