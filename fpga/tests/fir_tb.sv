// Driven by test_fir.py: replays bits.hex on the PDM pins, writes the frame bytes to frames.hex.
`timescale 1ns/1ps
module fir_tb;
    parameter MODE = 0, GAIN = 2, FRAMES = 150, PERIODS = 1;
    reg clk = 0, ft_clk = 0;
    always #10.1725 clk = ~clk;
    always #8.333 ft_clk = ~ft_clk;

    reg [63:0] bits [0:PERIODS-1];
    reg [63:0] cur = 0;
    reg [31:0] sel_gnd = 0, sel_vdd = 0;
    wire pdm_clk;
    wire [31:0] data;
    assign #28 data = pdm_clk ? sel_vdd : sel_gnd;

    // Skip the slow warm-up clock: this test checks the 3.072 MHz data path.
    soniccam_top #(.WARMUP_LOG2(0)) dut (
        .osc_49m152(clk), .pdm_clk_out(pdm_clk), .pdm_d(data),
        .ft_clkout(ft_clk), .ft_rxf_n(1'b1), .ft_txe_n(1'b0),
        .spi_cs_n(1'b1), .spi_sck(1'b0), .spi_mosi(1'b0), .ext_trig(1'b0)
    );

    integer i, n = 0, f, count = 0;
    always @(cur)
        for (i = 0; i < 32; i = i + 1) begin
            sel_gnd[i] = cur[2*i];
            sel_vdd[i] = cur[2*i+1];
        end

    // After each capture, present the next PDM sample.
    always @(posedge dut.pdm_sample_strobe) begin
        cur = (n < PERIODS) ? bits[n] : 64'd0;
        n = n + 1;
    end

    always @(posedge clk)
        if (dut.fifo_wr_en) begin
            $fdisplay(f, "%02x", dut.fifo_wr_data);
            count = count + 1;
            if (count == FRAMES * 132) begin
                $display("DONE overrun=%0d", dut.overrun_cnt);
                $finish;
            end
        end

    initial begin
        $readmemh("bits.hex", bits);
        f = $fopen("frames.hex", "w");
        force dut.reg_stream_en = 1'b1;
        force dut.reg_mode = MODE;
        force dut.reg_gain_shift = GAIN;
        #(PERIODS * 326 + 100000) $fatal(1, "timed out after %0d bytes", count);
    end
endmodule
