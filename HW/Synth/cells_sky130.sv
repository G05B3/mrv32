// Replaces mrv32_clock_gate.sv and mrv32_latch.sv of HW/RTL in synthesis: the same functions as
// cells of SKY130. Built from ordinary gates instead, they could have false pulses.
module mrv32_clock_gate(input logic clk, input logic en, output logic gclk);
    sky130_fd_sc_hd__dlclkp_1 gate(.CLK(clk), .GATE(en), .GCLK(gclk));
endmodule

module mrv32_latch #(parameter integer WIDTH = 32) (
    input logic rst_n, input logic en, input logic [WIDTH-1:0] d, output logic [WIDTH-1:0] q
);
    for (genvar i = 0; i < WIDTH; i++) begin : gen_bit
        sky130_fd_sc_hd__dlrtp_1 latch(.RESET_B(rst_n), .GATE(en), .D(d[i]), .Q(q[i]));
    end
endmodule
