// From fpga/:
// iverilog -g2012 -s pdm_order_tb -o pdm_order.vvp soniccam_top.v tests/pdm_order_tb.sv
// vvp pdm_order.vvp
`timescale 1ns/1ps
module pdm_order_tb;
    reg clk = 0;
    always #10.1725 clk = ~clk;

    wire pdm_clk;
    reg [31:0] sel_gnd = 0;
    reg [31:0] sel_vdd = 0;
    // SPH0641LM4H-1 Table 7: GND drives after falling, VDD after rising.
    // Model the typical 28 ns clock-to-data delay on each shared line.
    wire [31:0] data;
    assign #28 data = pdm_clk ? sel_vdd : sel_gnd;

    // 64 warm-up sample periods = 32 slow clocks before 3.072 MHz
    soniccam_top #(.WARMUP_LOG2(6)) dut (
        .osc_49m152(clk), .pdm_clk_out(pdm_clk), .pdm_d(data),
        .ft_clkout(1'b0), .ft_rxf_n(1'b1), .ft_txe_n(1'b1),
        .spi_cs_n(1'b1), .spi_sck(1'b0), .spi_mosi(1'b0), .ext_trig(1'b0)
    );

    // Every half-period is 16 clocks (1.536 MHz) and then 8 (3.072 MHz):
    // never shorter, and never slow again after the switch.
    integer half = 0, slow_halves = 0, fast_halves = 0;
    reg prev = 0;
    always @(negedge clk) if (dut.rst_n) begin
        if (pdm_clk === prev) half = half + 1;
        else begin
            if (prev === 1'b0 && slow_halves == 0 && fast_halves == 0) ; // first rise
            else if (half == 16 && fast_halves == 0) slow_halves = slow_halves + 1;
            else if (half == 8 && slow_halves != 0) fast_halves = fast_halves + 1;
            else $fatal(1, "bad PDM half-period: %0d clocks", half);
            half = 1;
            prev = pdm_clk;
        end
    end

    integer ch;
    reg [63:0] expected;
    initial begin
        // Skip warm-up and the first capture after it.
        @(posedge dut.warm_done);
        @(posedge dut.pdm_sample_strobe);
        for (ch = 0; ch < 64; ch = ch + 1) begin
            @(negedge clk);
            // Rev 1: MK1, MK3, ... have SELECT grounded, MK2, MK4, ... high.
            sel_gnd = ch[0] ? 0 : (32'b1 << (ch / 2));
            sel_vdd = ch[0] ? (32'b1 << (ch / 2)) : 0;
            expected = 64'b1 << ch;
            @(posedge dut.pdm_sample_strobe);
            #1;
            if (dut.pdm_bits !== expected)
                $fatal(1, "MK%0d expected %h, got %h", ch + 1, expected, dut.pdm_bits);
        end
        if (slow_halves < 60 || fast_halves < 100)
            $fatal(1, "warm-up clock: %0d slow, %0d fast half-periods", slow_halves, fast_halves);
        $display("PASS: MK1..MK64 map to pdm_bits[0..63]");
        $finish;
    end

    initial #200000 $fatal(1, "PDM capture timed out");
endmodule
