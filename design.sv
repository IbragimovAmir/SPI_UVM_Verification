////////////////////////////////////////////////////
// FILE 1: design.sv
// SPI Slave DUT + Interface
////////////////////////////////////////////////////

`timescale 1ns / 1ps

// ===================================================================
//  INTERFACE
// ===================================================================
//
//  SPI uses four physical wires:
//    SCLK   — serial clock, always driven by the master
//    MOSI   — data from master to slave
//    MISO   — data from slave to master
//    CS_N   — chip-select, active-low; frames exactly one transaction
//
//  The interface also carries a system clock (clk) and reset (rst_n)
//  so that clocking blocks can be defined for the UVM driver/monitor.
//  The slave uses clk/rst_n for its write-back and error logic.
//
// ===================================================================
interface spi_if (input logic clk, input logic rst_n);

    logic sclk;   // SPI clock (master-driven)
    logic mosi;   // Master Out Slave In
    logic miso;   // Master In Slave Out
    logic cs_n;   // Chip Select, active low
    logic slverr; // Slave error flag (invalid address)

    // Driver clocking block — master perspective
    clocking driver_cb @(posedge clk);
        default input #1 output #1;
        output sclk;
        output mosi;
        output cs_n;
        input  miso;
        input  slverr;
    endclocking

    // Monitor clocking block
    clocking monitor_cb @(posedge clk);
        default input #1 output #1;
        input sclk;
        input mosi;
        input cs_n;
        input miso;
        input slverr;
    endclocking

    modport DRIVER  (clocking driver_cb,  input clk, rst_n);
    modport MONITOR (clocking monitor_cb, input clk, rst_n);
    modport slave   (input  sclk, mosi, cs_n, clk, rst_n,
                     output miso, slverr);

endinterface : spi_if


// ===================================================================
//  DUT — SPI Slave  (Mode 0: CPOL=0, CPHA=0)
//
//  -------  Frame format (16 SCLK cycles, CS_N low throughout) ------
//
//    Bit  15     : R/nW — 1 = read, 0 = write
//    Bits [14:8] : 7-bit address   (only addr 7'h00 is implemented)
//    Bits [7:0]  : data byte
//
//  -------  Timing summary  ----------------------------------------
//
//    Rising  SCLK : slave samples MOSI, shifts into rx_shift
//    Falling SCLK : slave changes MISO (Mode 0 output rule)
//
//    After 8 rising edges the command byte is complete and latched.
//    On the very next falling edge the slave loads tx_shift with the
//    register value (read) or 0xFF (write / error) so MISO is valid
//    before the 9th rising edge that the master samples.
//
//    CS_N rising edge (system-clock domain) triggers the write-back
//    and the one-cycle slverr pulse.
//
// ===================================================================
module spi_slave (spi_if.slave spi);

    // Single 8-bit register at address 0x00
    logic [7:0] reg_data;

    // SCLK-domain shift-register state
    logic [3:0] bit_cnt  = 4'd0;    // counts rising SCLK edges within a frame
    logic [7:0] rx_shift = 8'h00;   // MOSI shift register, MSB first
    logic [7:0] tx_shift = 8'hFF;   // MISO shift register, MSB first

    // Command decoded from first 8 bits (latched at bit_cnt == 7)
    // These are NOT reset on CS_N so the system-clock domain can read
    // them safely after CS_N deasserts (frame_done window).
    logic       cmd_rnw  = 1'b0;   // 1 = read, 0 = write
    logic [6:0] cmd_addr = 7'h00;  // target address

    // CS_N edge detector (system clock domain)
    logic cs_n_d;
    wire  frame_done = spi.cs_n && !cs_n_d;  // rising edge of CS_N

    // -------------------------------------------------------------------
    // Rising SCLK — shift in MOSI, count bits, latch command at bit 7
    //
    // Only bit_cnt is reset on posedge CS_N.  rx_shift, cmd_rnw, and
    // cmd_addr intentionally retain their last-frame values so that the
    // system-clock frame_done logic can still read them after CS_N rises.
    // -------------------------------------------------------------------
    always_ff @(posedge spi.sclk or posedge spi.cs_n) begin
        if (spi.cs_n) begin
            bit_cnt  <= 4'd0;   // restart bit counter for next frame
        end else begin
            rx_shift <= {rx_shift[6:0], spi.mosi};
            bit_cnt  <= bit_cnt + 1;            // natural 4-bit wrap 15→0

            if (bit_cnt == 4'd7) begin
                // All 8 command bits have arrived; decode them now.
                // {rx_shift[6:0], spi.mosi} is the complete incoming byte.
                cmd_rnw  <= {rx_shift[6:0], spi.mosi}[7];
                cmd_addr <= {rx_shift[6:0], spi.mosi}[6:0];
            end
        end
    end

    // -------------------------------------------------------------------
    // Falling SCLK — load / shift MISO for the data phase
    //
    //   After 8 rising edges bit_cnt == 8.  The first falling edge of the
    //   data phase therefore sees bit_cnt == 8 and loads tx_shift.
    //   Subsequent falling edges shift it left so the next bit is ready.
    // -------------------------------------------------------------------
    always_ff @(negedge spi.sclk or posedge spi.cs_n) begin
        if (spi.cs_n) begin
            tx_shift <= 8'hFF;
        end else if (bit_cnt == 4'd8) begin
            // First data-phase falling edge: load read data or idle pattern
            tx_shift <= (cmd_rnw && cmd_addr == 7'h00) ? reg_data : 8'hFF;
        end else begin
            tx_shift <= {tx_shift[6:0], 1'b1};
        end
    end

    // MISO is high-Z when CS_N is deasserted (bus release)
    assign spi.miso = spi.cs_n ? 1'bz : tx_shift[7];

    // -------------------------------------------------------------------
    // System clock — CS_N edge detection, register write, error flag
    // -------------------------------------------------------------------
    always_ff @(posedge spi.clk or negedge spi.rst_n) begin
        if (!spi.rst_n) begin
            reg_data   <= 8'h00;
            spi.slverr <= 1'b0;
            cs_n_d     <= 1'b1;
        end else begin
            cs_n_d <= spi.cs_n;

            if (frame_done) begin
                // Update register on valid write
                if (!cmd_rnw && cmd_addr == 7'h00)
                    reg_data <= rx_shift;
                // Hold slverr until the next frame completes:
                // set on error address, clear on valid address.
                // Between frames the value is retained so the driver
                // and monitor can read it during the inter-frame gap.
                spi.slverr <= (cmd_addr != 7'h00);
            end
        end
    end

endmodule : spi_slave
