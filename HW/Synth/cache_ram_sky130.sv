// mrv32_cache_ram made of one OpenRAM block of SKY130, for synthesis. Fits caches of up to
// 2 KB with 1 or 2 ways and of up to 4 KB with 4 ways; smaller ones leave a part of the block unused
module mrv32_cache_ram #(
    parameter integer WIDTH = 64,
    parameter integer WORDS = 256
) (
    input  logic                     clk,
    input  logic                     read,
    input  logic [$clog2(WORDS)-1:0] raddr,
    output logic [WIDTH-1:0]         rdata,
    input  logic [WIDTH/8-1:0]       wstrb,
    input  logic [$clog2(WORDS)-1:0] waddr,
    input  logic [WIDTH-1:0]         wdata
);
    generate
    if (WIDTH == 32) begin : gen_32             // two words side by side
        logic half;
        logic [63:0] both;
        always_ff @(posedge clk) if (read) half <= raddr[0];
        assign rdata = half ? both[63:32] : both[31:0];
        sky130_sram_1rw1r_64x256_8 ram (
            .clk0(clk), .csb0(!(|wstrb)), .web0(1'b0), .wmask0(waddr[0] ? {wstrb, 4'b0} : {4'b0, wstrb}),
            .addr0(8'(waddr >> 1)), .din0({2{wdata}}), .dout0(),
            .clk1(clk), .csb1(!read), .addr1(8'(raddr >> 1)), .dout1(both));
    end else if (WIDTH == 64) begin : gen_64
        sky130_sram_1rw1r_64x256_8 ram (
            .clk0(clk), .csb0(!(|wstrb)), .web0(1'b0), .wmask0(wstrb), .addr0(8'(waddr)), .din0(wdata), .dout0(),
            .clk1(clk), .csb1(!read), .addr1(8'(raddr)), .dout1(rdata));
    end else begin : gen_128
        sky130_sram_1rw1r_128x256_8 ram (
            .clk0(clk), .csb0(!(|wstrb)), .web0(1'b0), .wmask0(wstrb), .addr0(8'(waddr)), .din0(wdata), .dout0(),
            .clk1(clk), .csb1(!read), .addr1(8'(raddr)), .dout1(rdata));
    end
    endgenerate
endmodule
