// iverilog -g2012 -s fifo_tb soniccam_top.v tests/fifo_tb.sv && vvp a.out
`timescale 1ns/1ps
module fifo_tb;
    reg wclk = 0, rclk = 0, rst_n = 0, wr_en = 0;
    always #10 wclk = ~wclk;
    always #8 rclk = ~rclk;
    wire full;
    wire [4:0] used;
    async_fifo #(.DW(8), .AW(4)) dut (.wr_clk(wclk), .wr_rst_n(rst_n), .wr_en(wr_en), .wr_data(8'h5A),
        .wr_full(full), .wr_used(used), .rd_clk(rclk), .rd_rst_n(rst_n), .rd_en(1'b0), .rd_data(), .rd_empty());
    initial begin
        repeat (5) @(negedge wclk);
        rst_n = 1;
        repeat (5) @(negedge wclk);
        wr_en = 1;
        repeat (40) @(negedge wclk);
        if (full !== 1'b1 || used !== 5'd16) $fatal(1, "FAIL full=%b used=%0d", full, used);
        $display("PASS: FIFO holds 16 and reports full");
        $finish;
    end
endmodule
