// The chip at the end of a pipe, for tests/test_e2e_pipeline.py: no cocotb and no model.  Each line of stdin is one order:
//
//   <clocks> <ui_in, hex>      these inputs from the next falling edge of the clock on, for so many clocks
//   0 0                        answer now
//   -<clocks> 0                so many clocks have gone by: only for a chip without a race and without a thread that runs, where the microseconds of do_stream.sv are all that counts on
//
// and stdout gets the levels as <clocks> <drain, hex> <uo_out, hex>, whenever they change, seen at the falling edge in front of the next inputs, and a dot behind each answer.  `drain` is the only net that is not a pin: whether the race
// holds a thread until its last frame is out, which scripts/demo_cli.py measures.  +vcd=FILE records the clock and the pins.
`timescale 1ns/1ps
module pipe;
  localparam STDIN = 32'h8000_0000, STDOUT = 32'h8000_0001;
  reg        clk = 1'b0, rst_n = 1'b0;
  reg  [7:0] ui_in = 8'h80;
  wire [7:0] uo_out, uio_out, uio_oe;
  integer    clocks, n, same = 0;
  reg  [7:0] next_ui;
  reg  [9:0] now, old;
  reg [8*256-1:0] file;

  tt_um_cop4047_proto_emu chip (.ui_in, .uo_out, .uio_in(8'h00), .uio_out, .uio_oe, .ena(1'b1), .clk, .rst_n);
  always #8 clk = !clk;

  initial begin
    if ($value$plusargs("vcd=%s", file)) begin
      $dumpfile(file);
      $dumpvars(0, clk, ui_in, uo_out);
    end
    repeat (5) @(negedge clk);
    rst_n = 1'b1;
    while ($fscanf(STDIN, "%d %h", clocks, next_ui) == 2)
      if (clocks == 0) begin
        if (same != 0) $fwrite(STDOUT, "%0d %h %h\n", same, old[9:8], old[7:0]);
        same = 0;
        $fwrite(STDOUT, ".\n");
        $fflush(STDOUT);
      end else if (clocks < 0) begin
        if (!(chip.u_core.run === 2'b00 && chip.u_core.race_on === 1'b0 && chip.u_core.u_stream.pre < 60)) $fatal(1, "a chip that is not idle cannot be put ahead");
        n = (chip.u_core.u_stream.now * 60 + chip.u_core.u_stream.pre + (-clocks) % 3932160) % 3932160;      // 65,536 us
        chip.u_core.u_stream.now = n / 60;
        chip.u_core.u_stream.pre = n % 60;
      end else begin
        ui_in = next_ui;
        for (n = 0; n < clocks; n = n + 1) begin
          @(negedge clk);
          now = {chip.u_core.drain, uo_out};
          if (same != 0 && now !== old) begin
            $fwrite(STDOUT, "%0d %h %h\n", same, old[9:8], old[7:0]);
            same = 0;
          end
          old = now;
          same = same + 1;
        end
      end
    $finish(0);                                  // without a word on stdout
  end
endmodule
