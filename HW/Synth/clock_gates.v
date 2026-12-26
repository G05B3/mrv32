// Models of the SKY130 clock gates, whose function is not in the timing library: a latch that is
// open while the clock is low, and an AND. Used by gatesim.sh and power.sh.
module sky130_fd_sc_hd__dlclkp_1(input CLK, input GATE, output GCLK);
  reg on;
  always_latch if (!CLK) on = GATE;
  assign GCLK = CLK & on;
endmodule
module sky130_fd_sc_hd__dlclkp_2(input CLK, input GATE, output GCLK);
  reg on;
  always_latch if (!CLK) on = GATE;
  assign GCLK = CLK & on;
endmodule
module sky130_fd_sc_hd__dlclkp_4(input CLK, input GATE, output GCLK);
  reg on;
  always_latch if (!CLK) on = GATE;
  assign GCLK = CLK & on;
endmodule
