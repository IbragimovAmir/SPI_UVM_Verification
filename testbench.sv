////////////////////////////////////////////////////
// FILE 2: testbench.sv
// UVM environment for the SPI slave DUT
// transaction → sequences → driver → monitor →
// scoreboard → agent → env → tests → tb top
////////////////////////////////////////////////////

`timescale 1ns / 1ps
`include "uvm_macros.svh"
import uvm_pkg::*;

// ===================================================================
//  TRANSACTION
// ===================================================================
class spi_transaction extends uvm_sequence_item;

    // Stimulus fields
    rand bit        rnw;    // 1 = read, 0 = write
    rand bit [6:0]  addr;   // 7-bit address (only 7'h00 is implemented)
    rand bit [7:0]  wdata;  // byte sent by master (dummy on reads)

    // Response fields (filled by driver / monitor)
    bit [7:0]  rdata;   // byte received on MISO
    bit        slverr;  // slave flagged an error

    // -------------------------------------------------------
    // Constraints
    // -------------------------------------------------------
    rand bit addr_err;
    constraint addr_err_dist_c { addr_err dist { 0 := 80, 1 := 20 }; }
    constraint addr_c {
        if (!addr_err) addr == 7'h00;
        else           addr inside { 7'h01, 7'h02, 7'h10, 7'h7F };
    }

    function new(string name = "spi_transaction");
        super.new(name);
    endfunction

    `uvm_object_utils_begin(spi_transaction)
        `uvm_field_int(rnw,    UVM_DEFAULT)
        `uvm_field_int(addr,   UVM_DEFAULT)
        `uvm_field_int(wdata,  UVM_DEFAULT)
        `uvm_field_int(rdata,  UVM_DEFAULT)
        `uvm_field_int(slverr, UVM_DEFAULT)
    `uvm_object_utils_end

    function string convert2string();
        if (rnw)
            return $sformatf("READ  addr=0x%02h rdata=0x%02h | SLVERR=%0b",
                             addr, rdata, slverr);
        else
            return $sformatf("WRITE addr=0x%02h wdata=0x%02h | SLVERR=%0b",
                             addr, wdata, slverr);
    endfunction

endclass : spi_transaction


// ===================================================================
//  SEQUENCES
// ===================================================================

// -------------------------------------------------------------------
// Base sequence — write/read helper tasks
// -------------------------------------------------------------------
class spi_base_seq extends uvm_sequence #(spi_transaction);
    `uvm_object_utils(spi_base_seq)

    function new(string name = "spi_base_seq");
        super.new(name);
    endfunction

    task do_write(bit [6:0] addr, bit [7:0] data);
        spi_transaction t = spi_transaction::type_id::create("wr");
        t.rnw   = 1'b0;
        t.addr  = addr;
        t.wdata = data;
        start_item(t);
        finish_item(t);
        `uvm_info("SEQ", $sformatf("Write addr=0x%02h data=0x%02h", addr, data), UVM_MEDIUM)
    endtask

    task do_read(bit [6:0] addr);
        spi_transaction t = spi_transaction::type_id::create("rd");
        t.rnw   = 1'b1;
        t.addr  = addr;
        t.wdata = 8'hFF;  // dummy
        start_item(t);
        finish_item(t);
        `uvm_info("SEQ", $sformatf("Read  addr=0x%02h", addr), UVM_MEDIUM)
    endtask

endclass : spi_base_seq

// -------------------------------------------------------------------
// Write-Read sequence
// Writes a value to 0x00 then reads it back
// -------------------------------------------------------------------
class spi_write_read_seq extends spi_base_seq;
    `uvm_object_utils(spi_write_read_seq)

    function new(string name = "spi_write_read_seq");
        super.new(name);
    endfunction

    virtual task body();
        `uvm_info("SEQ", "=== Write-Read Sequence ===", UVM_LOW)
        do_write(7'h00, 8'hDE); do_read(7'h00);
        do_write(7'h00, 8'hAD); do_read(7'h00);
        do_write(7'h00, 8'hBE); do_read(7'h00);
        do_write(7'h00, 8'hEF); do_read(7'h00);
        // Overwrite and verify new value
        do_write(7'h00, 8'h00); do_read(7'h00);
        do_write(7'h00, 8'hFF); do_read(7'h00);
    endtask

endclass : spi_write_read_seq

// -------------------------------------------------------------------
// Error sequence
// Accesses invalid addresses to trigger slverr
// -------------------------------------------------------------------
class spi_error_seq extends spi_base_seq;
    `uvm_object_utils(spi_error_seq)

    function new(string name = "spi_error_seq");
        super.new(name);
    endfunction

    virtual task body();
        `uvm_info("SEQ", "=== Error Sequence (invalid addresses) ===", UVM_LOW)
        do_write(7'h01, 8'hAA);  // invalid → slverr
        do_read (7'h01);          // invalid → slverr
        do_write(7'h10, 8'hBB);  // invalid → slverr
        do_read (7'h10);          // invalid → slverr
        do_write(7'h7F, 8'hCC);  // invalid → slverr
        do_read (7'h7F);          // invalid → slverr
    endtask

endclass : spi_error_seq

// -------------------------------------------------------------------
// Reset sequence
// Reads addr 0x00 immediately after reset — must return 0x00
// -------------------------------------------------------------------
class spi_reset_seq extends spi_base_seq;
    `uvm_object_utils(spi_reset_seq)

    function new(string name = "spi_reset_seq");
        super.new(name);
    endfunction

    virtual task body();
        `uvm_info("SEQ", "=== Reset Check Sequence ===", UVM_LOW)
        do_read(7'h00);
    endtask

endclass : spi_reset_seq

// -------------------------------------------------------------------
// Random sequence
// -------------------------------------------------------------------
class spi_random_seq extends spi_base_seq;
    `uvm_object_utils(spi_random_seq)

    int unsigned num_txns = 20;

    function new(string name = "spi_random_seq");
        super.new(name);
    endfunction

    virtual task body();
        spi_transaction t;
        `uvm_info("SEQ", "=== Random Sequence ===", UVM_LOW)
        repeat (num_txns) begin
            t = spi_transaction::type_id::create("t");
            assert(t.randomize()) else `uvm_fatal("SEQ", "Randomization failed");
            start_item(t);
            finish_item(t);
        end
    endtask

endclass : spi_random_seq

// -------------------------------------------------------------------
// Back-to-back sequence
// Issues transactions with the minimum allowed inter-frame gap
// -------------------------------------------------------------------
class spi_back2back_seq extends spi_base_seq;
    `uvm_object_utils(spi_back2back_seq)

    function new(string name = "spi_back2back_seq");
        super.new(name);
    endfunction

    virtual task body();
        `uvm_info("SEQ", "=== Back-to-Back Sequence ===", UVM_LOW)
        do_write(7'h00, 8'h11);
        do_write(7'h00, 8'h22);
        do_write(7'h00, 8'h33);
        do_write(7'h00, 8'h44);
        do_read (7'h00);  // must see last write: 0x44
        do_write(7'h00, 8'hAB); do_read(7'h00);
        do_write(7'h00, 8'hCD); do_read(7'h00);
    endtask

endclass : spi_back2back_seq

// -------------------------------------------------------------------
// Boundary data sequence
// Writes corner-case bit patterns and reads each back
// -------------------------------------------------------------------
class spi_boundary_data_seq extends spi_base_seq;
    `uvm_object_utils(spi_boundary_data_seq)

    function new(string name = "spi_boundary_data_seq");
        super.new(name);
    endfunction

    virtual task body();
        `uvm_info("SEQ", "=== Boundary Data Sequence ===", UVM_LOW)
        do_write(7'h00, 8'hFF); do_read(7'h00);  // all ones
        do_write(7'h00, 8'h00); do_read(7'h00);  // all zeros
        do_write(7'h00, 8'h55); do_read(7'h00);  // alternating 0101_0101
        do_write(7'h00, 8'hAA); do_read(7'h00);  // alternating 1010_1010
        do_write(7'h00, 8'h01); do_read(7'h00);  // LSB only
        do_write(7'h00, 8'h80); do_read(7'h00);  // MSB only
    endtask

endclass : spi_boundary_data_seq

// -------------------------------------------------------------------
// Mixed valid+invalid sequence
// Interleaves good and bad address accesses; reg_data must hold across
// -------------------------------------------------------------------
class spi_mixed_seq extends spi_base_seq;
    `uvm_object_utils(spi_mixed_seq)

    function new(string name = "spi_mixed_seq");
        super.new(name);
    endfunction

    virtual task body();
        `uvm_info("SEQ", "=== Mixed Valid/Invalid Sequence ===", UVM_LOW)
        do_write(7'h00, 8'hCA);          // valid write
        do_read (7'h00);                  // valid read  → 0xCA
        do_write(7'h01, 8'hFF);          // invalid — must NOT touch reg_data
        do_read (7'h00);                  // must still see 0xCA
        do_read (7'h7F);                  // invalid read
        do_read (7'h00);                  // must still see 0xCA
        do_write(7'h00, 8'hFE);          // valid write
        do_read (7'h00);                  // must see 0xFE
    endtask

endclass : spi_mixed_seq


// -------------------------------------------------------------------
// Re-read consistency sequence
// Write once, read 5 times — all reads must return the same value,
// proving that reads are non-destructive and the register holds state.
// -------------------------------------------------------------------
class spi_reread_seq extends spi_base_seq;
    `uvm_object_utils(spi_reread_seq)

    function new(string name = "spi_reread_seq");
        super.new(name);
    endfunction

    virtual task body();
        `uvm_info("SEQ", "=== Re-read Consistency Sequence ===", UVM_LOW)
        do_write(7'h00, 8'hA5);       // plant a known value
        repeat(5) do_read(7'h00);     // five consecutive reads — must all match
    endtask

endclass : spi_reread_seq

// -------------------------------------------------------------------
// Walking-bit data sequence
// For each bit position 0–7: write (1<<i), read back.
// Isolates single stuck-at faults in the MOSI/MISO shift logic.
// -------------------------------------------------------------------
class spi_walking_bit_seq extends spi_base_seq;
    `uvm_object_utils(spi_walking_bit_seq)

    function new(string name = "spi_walking_bit_seq");
        super.new(name);
    endfunction

    virtual task body();
        `uvm_info("SEQ", "=== Walking-Bit Data Sequence ===", UVM_LOW)
        for (int i = 0; i < 8; i++) begin
            do_write(7'h00, 8'h01 << i);
            do_read (7'h00);
        end
    endtask

endclass : spi_walking_bit_seq

// -------------------------------------------------------------------
// Write-zero after non-zero sequence
// Write 0xFF, read back (expect 0xFF), then write 0x00, read back
// (expect 0x00).  Catches sticky-bit bugs where ones cannot be cleared.
// -------------------------------------------------------------------
class spi_write_zero_seq extends spi_base_seq;
    `uvm_object_utils(spi_write_zero_seq)

    function new(string name = "spi_write_zero_seq");
        super.new(name);
    endfunction

    virtual task body();
        `uvm_info("SEQ", "=== Write-Zero After Non-Zero Sequence ===", UVM_LOW)
        do_write(7'h00, 8'hFF); do_read(7'h00);   // load all-ones
        do_write(7'h00, 8'h00); do_read(7'h00);   // overwrite with zero
    endtask

endclass : spi_write_zero_seq


// ===================================================================
//  DRIVER
//  Implements SPI master timing using the system clock.
//
//  SCLK period  = 8 system clocks  (HALF_PER = 4 per half-period)
//  Frame        = 16 SCLK cycles   (8 cmd bits + 8 data bits)
//  Mode 0       : SCLK idle low; slave samples MOSI on rising edge;
//                 slave changes MISO on falling edge.
// ===================================================================
class spi_driver extends uvm_driver #(spi_transaction);
    `uvm_component_utils(spi_driver)

    virtual spi_if vif;

    localparam int HALF_PER   = 4;   // system clocks per SCLK half-period
    localparam int FRAME_BITS = 16;

    function new(string name = "spi_driver", uvm_component parent = null);
        super.new(name, parent);
    endfunction

    virtual function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        if (!uvm_config_db #(virtual spi_if)::get(this, "", "vif", vif))
            `uvm_fatal("DRV", "Cannot get virtual interface from config_db")
    endfunction

    virtual task run_phase(uvm_phase phase);
        spi_transaction tc;
        idle_bus();

        forever begin
            seq_item_port.get_next_item(tc);
            drive_frame(tc);
            seq_item_port.item_done();
        end
    endtask

    // Hold bus in safe idle state
    task idle_bus();
        @(vif.driver_cb);
        vif.driver_cb.cs_n <= 1'b1;
        vif.driver_cb.sclk <= 1'b0;
        vif.driver_cb.mosi <= 1'b0;
    endtask

    // Drive a complete 16-bit SPI frame
    //
    //  Frame layout (MSB first):
    //    [15]    = rnw
    //    [14:8]  = addr
    //    [7:0]   = wdata
    //
    //  MISO is sampled on the rising SCLK edge during the data phase
    //  (bits [7:0], i.e. when loop index i < 8).
    task drive_frame(spi_transaction tc);
        logic [15:0] frame;
        logic [7:0]  miso_data;

        frame = {tc.rnw, tc.addr, tc.wdata};

        // --- Assert CS_N, hold SCLK low ---
        @(vif.driver_cb);
        vif.driver_cb.cs_n <= 1'b0;
        vif.driver_cb.sclk <= 1'b0;
        repeat(2) @(vif.driver_cb);  // CS_N setup time before first SCLK

        // --- Shift out 16 bits, MSB first ---
        for (int i = FRAME_BITS - 1; i >= 0; i--) begin

            // Set MOSI while SCLK is low (Mode 0: data valid before rising edge)
            vif.driver_cb.mosi <= frame[i];
            repeat(HALF_PER) @(vif.driver_cb);

            // Rising SCLK — slave samples MOSI here
            vif.driver_cb.sclk <= 1'b1;
            repeat(HALF_PER - 1) @(vif.driver_cb);

            // Sample MISO in the data phase (second byte, i < 8)
            // MISO was loaded by the slave on the previous falling edge, so
            // it is stable well before this point.
            if (i < 8)
                miso_data[i] = vif.driver_cb.miso;

            @(vif.driver_cb);

            // Falling SCLK — slave will update MISO for the next bit
            vif.driver_cb.sclk <= 1'b0;
        end

        // --- Deassert CS_N ---
        repeat(2) @(vif.driver_cb);
        vif.driver_cb.cs_n <= 1'b1;
        vif.driver_cb.mosi <= 1'b0;

        // Wait for slverr to propagate through the two FF stages in the DUT:
        //   cycle 0 : CS_N goes high (frame_done fires on next posedge)
        //   cycle 1 : frame_done = 1  → slverr FF loaded
        //   cycle 2 : slverr output stable
        //   cycle 3+: clocking-block input #1 skew
        repeat(5) @(vif.driver_cb);

        // Capture response into transaction
        tc.rdata  = miso_data;
        tc.slverr = vif.driver_cb.slverr;

        `uvm_info("DRV", $sformatf("Frame done: %s", tc.convert2string()), UVM_MEDIUM)

        // Minimum inter-frame gap
        repeat(4) @(vif.driver_cb);

    endtask

endclass : spi_driver


// ===================================================================
//  MONITOR
//  Reconstructs transactions by watching CS_N and SCLK transitions
//  on the system clock.  Reports one spi_transaction per frame.
// ===================================================================
class spi_monitor extends uvm_monitor;
    `uvm_component_utils(spi_monitor)

    virtual spi_if                       vif;
    uvm_analysis_port #(spi_transaction) ap;

    function new(string name = "spi_monitor", uvm_component parent = null);
        super.new(name, parent);
        ap = new("ap", this);
    endfunction

    virtual function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        if (!uvm_config_db #(virtual spi_if)::get(this, "", "vif", vif))
            `uvm_fatal("MON", "Cannot get virtual interface from config_db")
    endfunction

    virtual task run_phase(uvm_phase phase);
        logic prev_cs_n  = 1'b1;
        logic prev_sclk  = 1'b0;
        logic [15:0] frame_mosi;  // MOSI bits captured at each rising SCLK
        logic [7:0]  frame_miso;  // MISO bits captured during data phase
        int          bit_idx;     // how many rising SCLK edges seen this frame

        forever begin
            @(vif.monitor_cb);

            // --- CS_N falling: start of a new frame ---
            if (!vif.monitor_cb.cs_n && prev_cs_n) begin
                frame_mosi = '0;
                frame_miso = '0;
                bit_idx    = 0;
                `uvm_info("MON", "Frame start", UVM_HIGH)
            end

            // --- Rising SCLK while CS_N is low: capture bits ---
            //     MOSI  → frame_mosi[15-bit_idx]  (MSB arrives first)
            //     MISO  → frame_miso[15-bit_idx]  (only during data phase,
            //             bit_idx 8..15 correspond to data byte [7:0])
            if (!vif.monitor_cb.cs_n          &&
                 vif.monitor_cb.sclk          &&
                !prev_sclk                    &&
                 bit_idx < 16) begin

                frame_mosi[15 - bit_idx] = vif.monitor_cb.mosi;

                // Data phase: bit_idx 8..15 → frame_miso[7..0]
                if (bit_idx >= 8)
                    frame_miso[15 - bit_idx] = vif.monitor_cb.miso;

                bit_idx++;
            end

            // --- CS_N rising: frame complete ---
            if (vif.monitor_cb.cs_n && !prev_cs_n) begin

                if (bit_idx == 16) begin
                    spi_transaction t;

                    // Match the driver's slverr settle delay
                    repeat(5) @(vif.monitor_cb);

                    t          = spi_transaction::type_id::create("mon_t");
                    t.rnw      = frame_mosi[15];
                    t.addr     = frame_mosi[14:8];
                    t.wdata    = frame_mosi[7:0];
                    t.rdata    = frame_miso;
                    t.slverr   = vif.monitor_cb.slverr;

                    `uvm_info("MON", $sformatf("Captured: %s", t.convert2string()), UVM_MEDIUM)
                    ap.write(t);

                    // Update edge-detection state after the wait
                    prev_cs_n = vif.monitor_cb.cs_n;
                    prev_sclk = vif.monitor_cb.sclk;
                    continue;  // skip the update at the bottom this iteration

                end else begin
                    `uvm_warning("MON", $sformatf(
                        "Incomplete frame — only %0d bits received", bit_idx))
                end
            end

            prev_cs_n = vif.monitor_cb.cs_n;
            prev_sclk = vif.monitor_cb.sclk;
        end
    endtask

endclass : spi_monitor


// ===================================================================
//  SCOREBOARD
//  Reference model: one 8-bit register at address 7'h00.
//
//  Checks:
//    1. slverr is asserted iff addr != 7'h00
//    2. After a valid write, the next valid read returns the same byte
//    3. An invalid write must NOT corrupt the stored value
// ===================================================================
class spi_scoreboard extends uvm_scoreboard;
    `uvm_component_utils(spi_scoreboard)

    uvm_analysis_imp #(spi_transaction, spi_scoreboard) recv;

    logic [7:0] shadow_reg;   // mirrors the DUT's reg_data

    int unsigned pass_cnt;
    int unsigned fail_cnt;

    function new(string name = "spi_scoreboard", uvm_component parent = null);
        super.new(name, parent);
        recv       = new("recv", this);
        shadow_reg = 8'h00;
        pass_cnt   = 0;
        fail_cnt   = 0;
    endfunction

    virtual function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        shadow_reg = 8'h00;
    endfunction

    virtual function void write(input spi_transaction t);
        bit exp_slverr;

        `uvm_info("SCO", $sformatf("Checking: %s", t.convert2string()), UVM_MEDIUM)

        // -------------------------------------------------------
        // Check 1 — slverr expectation
        // -------------------------------------------------------
        exp_slverr = (t.addr != 7'h00);

        if (t.slverr !== exp_slverr) begin
            `uvm_error("SCO", $sformatf(
                "SLVERR FAIL addr=0x%02h : got=%0b exp=%0b",
                t.addr, t.slverr, exp_slverr))
            fail_cnt++;
        end else begin
            `uvm_info("SCO", $sformatf(
                "SLVERR PASS addr=0x%02h : SLVERR=%0b", t.addr, t.slverr), UVM_LOW)
            pass_cnt++;
        end

        // Skip data checks for error transactions (reg_data untouched)
        if (exp_slverr) return;

        if (!t.rnw) begin
            // -------------------------------------------------------
            // Check 2 — valid write: update shadow model
            // -------------------------------------------------------
            shadow_reg = t.wdata;
            `uvm_info("SCO", $sformatf(
                "WRITE  addr=0x%02h data=0x%02h → shadow=0x%02h",
                t.addr, t.wdata, shadow_reg), UVM_LOW)

        end else begin
            // -------------------------------------------------------
            // Check 3 — valid read: compare MISO against shadow
            // -------------------------------------------------------
            if (t.rdata === shadow_reg) begin
                `uvm_info("SCO", $sformatf(
                    "READ   PASS addr=0x%02h : got=0x%02h exp=0x%02h",
                    t.addr, t.rdata, shadow_reg), UVM_LOW)
                pass_cnt++;
            end else begin
                `uvm_error("SCO", $sformatf(
                    "READ   FAIL addr=0x%02h : got=0x%02h exp=0x%02h",
                    t.addr, t.rdata, shadow_reg))
                fail_cnt++;
            end
        end

    endfunction

    virtual function void report_phase(uvm_phase phase);
        `uvm_info("SCO", $sformatf(
            "\n\n========================================\n  SPI SCOREBOARD SUMMARY\n  PASSED : %0d\n  FAILED : %0d\n========================================\n",
            pass_cnt, fail_cnt), UVM_NONE)
        if (fail_cnt > 0)
            `uvm_error("SCO", "*** VERIFICATION FAILED ***")
        else
            `uvm_info("SCO",  "*** VERIFICATION PASSED ***", UVM_NONE)
    endfunction

endclass : spi_scoreboard


// ===================================================================
//  AGENT
// ===================================================================
class spi_agent extends uvm_agent;
    `uvm_component_utils(spi_agent)

    spi_driver                       drv;
    spi_monitor                      mon;
    uvm_sequencer #(spi_transaction) seqr;

    function new(string name = "spi_agent", uvm_component parent = null);
        super.new(name, parent);
    endfunction

    virtual function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        drv  = spi_driver ::type_id::create("drv",  this);
        mon  = spi_monitor::type_id::create("mon",  this);
        seqr = uvm_sequencer #(spi_transaction)::type_id::create("seqr", this);
    endfunction

    virtual function void connect_phase(uvm_phase phase);
        super.connect_phase(phase);
        drv.seq_item_port.connect(seqr.seq_item_export);
    endfunction

endclass : spi_agent


// ===================================================================
//  ENVIRONMENT
// ===================================================================
class spi_env extends uvm_env;
    `uvm_component_utils(spi_env)

    spi_agent      agent;
    spi_scoreboard scoreboard;

    function new(string name = "spi_env", uvm_component parent = null);
        super.new(name, parent);
    endfunction

    virtual function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        agent      = spi_agent     ::type_id::create("agent",      this);
        scoreboard = spi_scoreboard::type_id::create("scoreboard", this);
    endfunction

    virtual function void connect_phase(uvm_phase phase);
        super.connect_phase(phase);
        agent.mon.ap.connect(scoreboard.recv);
    endfunction

endclass : spi_env


// ===================================================================
//  TESTS
// ===================================================================

// Base test
class spi_base_test extends uvm_test;
    `uvm_component_utils(spi_base_test)
    spi_env env;

    function new(string name = "spi_base_test", uvm_component parent = null);
        super.new(name, parent);
    endfunction

    virtual function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        env = spi_env::type_id::create("env", this);
    endfunction

    virtual function void end_of_elaboration_phase(uvm_phase phase);
        uvm_top.print_topology();
    endfunction
endclass

// -------------------------------------------------------------------
// Full regression: all sequences in order
// -------------------------------------------------------------------
class spi_full_test extends spi_base_test;
    `uvm_component_utils(spi_full_test)

    function new(string name = "spi_full_test", uvm_component parent = null);
        super.new(name, parent);
    endfunction

    virtual task run_phase(uvm_phase phase);
        spi_reset_seq         rst_seq;
        spi_write_read_seq    wr_seq;
        spi_error_seq         err_seq;
        spi_mixed_seq         mix_seq;
        spi_back2back_seq     b2b_seq;
        spi_boundary_data_seq bnd_seq;
        spi_random_seq        rnd_seq;
        spi_reread_seq        rr_seq;
        spi_walking_bit_seq   walk_seq;
        spi_write_zero_seq    wz_seq;

        phase.raise_objection(this);
        `uvm_info("TEST", "=== SPI Full Regression Test ===", UVM_NONE)

        rst_seq  = spi_reset_seq        ::type_id::create("rst_seq");
        wr_seq   = spi_write_read_seq   ::type_id::create("wr_seq");
        err_seq  = spi_error_seq        ::type_id::create("err_seq");
        mix_seq  = spi_mixed_seq        ::type_id::create("mix_seq");
        b2b_seq  = spi_back2back_seq    ::type_id::create("b2b_seq");
        bnd_seq  = spi_boundary_data_seq::type_id::create("bnd_seq");
        rnd_seq  = spi_random_seq       ::type_id::create("rnd_seq");
        rr_seq   = spi_reread_seq       ::type_id::create("rr_seq");
        walk_seq = spi_walking_bit_seq  ::type_id::create("walk_seq");
        wz_seq   = spi_write_zero_seq   ::type_id::create("wz_seq");
        rnd_seq.num_txns = 20;

        rst_seq .start(env.agent.seqr);
        wr_seq  .start(env.agent.seqr);
        err_seq .start(env.agent.seqr);
        mix_seq .start(env.agent.seqr);
        b2b_seq .start(env.agent.seqr);
        bnd_seq .start(env.agent.seqr);
        rnd_seq .start(env.agent.seqr);
        rr_seq  .start(env.agent.seqr);
        walk_seq.start(env.agent.seqr);
        wz_seq  .start(env.agent.seqr);

        #500;
        phase.drop_objection(this);
    endtask
endclass

// -------------------------------------------------------------------
// Write-Read only
// -------------------------------------------------------------------
class spi_wr_test extends spi_base_test;
    `uvm_component_utils(spi_wr_test)

    function new(string name = "spi_wr_test", uvm_component parent = null);
        super.new(name, parent);
    endfunction

    virtual task run_phase(uvm_phase phase);
        spi_write_read_seq seq;
        phase.raise_objection(this);
        `uvm_info("TEST", "=== SPI Write-Read Test ===", UVM_NONE)
        seq = spi_write_read_seq::type_id::create("seq");
        seq.start(env.agent.seqr);
        #100;
        phase.drop_objection(this);
    endtask
endclass

// -------------------------------------------------------------------
// Error / slverr only
// -------------------------------------------------------------------
class spi_error_test extends spi_base_test;
    `uvm_component_utils(spi_error_test)

    function new(string name = "spi_error_test", uvm_component parent = null);
        super.new(name, parent);
    endfunction

    virtual task run_phase(uvm_phase phase);
        spi_error_seq seq;
        phase.raise_objection(this);
        `uvm_info("TEST", "=== SPI Error Test ===", UVM_NONE)
        seq = spi_error_seq::type_id::create("seq");
        seq.start(env.agent.seqr);
        #100;
        phase.drop_objection(this);
    endtask
endclass

// -------------------------------------------------------------------
// Mixed valid/invalid — register retention under error traffic
// -------------------------------------------------------------------
class spi_mixed_test extends spi_base_test;
    `uvm_component_utils(spi_mixed_test)

    function new(string name = "spi_mixed_test", uvm_component parent = null);
        super.new(name, parent);
    endfunction

    virtual task run_phase(uvm_phase phase);
        spi_mixed_seq seq;
        phase.raise_objection(this);
        `uvm_info("TEST", "=== SPI Mixed Valid/Invalid Test ===", UVM_NONE)
        seq = spi_mixed_seq::type_id::create("seq");
        seq.start(env.agent.seqr);
        #100;
        phase.drop_objection(this);
    endtask
endclass

// -------------------------------------------------------------------
// Back-to-back transfers
// -------------------------------------------------------------------
class spi_back2back_test extends spi_base_test;
    `uvm_component_utils(spi_back2back_test)

    function new(string name = "spi_back2back_test", uvm_component parent = null);
        super.new(name, parent);
    endfunction

    virtual task run_phase(uvm_phase phase);
        spi_back2back_seq seq;
        phase.raise_objection(this);
        `uvm_info("TEST", "=== SPI Back-to-Back Test ===", UVM_NONE)
        seq = spi_back2back_seq::type_id::create("seq");
        seq.start(env.agent.seqr);
        #100;
        phase.drop_objection(this);
    endtask
endclass

// -------------------------------------------------------------------
// Boundary data values
// -------------------------------------------------------------------
class spi_boundary_data_test extends spi_base_test;
    `uvm_component_utils(spi_boundary_data_test)

    function new(string name = "spi_boundary_data_test", uvm_component parent = null);
        super.new(name, parent);
    endfunction

    virtual task run_phase(uvm_phase phase);
        spi_boundary_data_seq seq;
        phase.raise_objection(this);
        `uvm_info("TEST", "=== SPI Boundary Data Test ===", UVM_NONE)
        seq = spi_boundary_data_seq::type_id::create("seq");
        seq.start(env.agent.seqr);
        #100;
        phase.drop_objection(this);
    endtask
endclass

// -------------------------------------------------------------------
// Random only
// -------------------------------------------------------------------
class spi_random_test extends spi_base_test;
    `uvm_component_utils(spi_random_test)

    function new(string name = "spi_random_test", uvm_component parent = null);
        super.new(name, parent);
    endfunction

    virtual task run_phase(uvm_phase phase);
        spi_random_seq seq;
        phase.raise_objection(this);
        `uvm_info("TEST", "=== SPI Random Test ===", UVM_NONE)
        seq = spi_random_seq::type_id::create("seq");
        seq.num_txns = 30;
        seq.start(env.agent.seqr);
        #200;
        phase.drop_objection(this);
    endtask
endclass


// -------------------------------------------------------------------
// Re-read consistency
// -------------------------------------------------------------------
class spi_reread_test extends spi_base_test;
    `uvm_component_utils(spi_reread_test)

    function new(string name = "spi_reread_test", uvm_component parent = null);
        super.new(name, parent);
    endfunction

    virtual task run_phase(uvm_phase phase);
        spi_reread_seq seq;
        phase.raise_objection(this);
        `uvm_info("TEST", "=== SPI Re-read Consistency Test ===", UVM_NONE)
        seq = spi_reread_seq::type_id::create("seq");
        seq.start(env.agent.seqr);
        #100;
        phase.drop_objection(this);
    endtask
endclass

// -------------------------------------------------------------------
// Walking-bit data
// -------------------------------------------------------------------
class spi_walking_bit_test extends spi_base_test;
    `uvm_component_utils(spi_walking_bit_test)

    function new(string name = "spi_walking_bit_test", uvm_component parent = null);
        super.new(name, parent);
    endfunction

    virtual task run_phase(uvm_phase phase);
        spi_walking_bit_seq seq;
        phase.raise_objection(this);
        `uvm_info("TEST", "=== SPI Walking-Bit Test ===", UVM_NONE)
        seq = spi_walking_bit_seq::type_id::create("seq");
        seq.start(env.agent.seqr);
        #100;
        phase.drop_objection(this);
    endtask
endclass

// -------------------------------------------------------------------
// Write-zero after non-zero
// -------------------------------------------------------------------
class spi_write_zero_test extends spi_base_test;
    `uvm_component_utils(spi_write_zero_test)

    function new(string name = "spi_write_zero_test", uvm_component parent = null);
        super.new(name, parent);
    endfunction

    virtual task run_phase(uvm_phase phase);
        spi_write_zero_seq seq;
        phase.raise_objection(this);
        `uvm_info("TEST", "=== SPI Write-Zero After Non-Zero Test ===", UVM_NONE)
        seq = spi_write_zero_seq::type_id::create("seq");
        seq.start(env.agent.seqr);
        #100;
        phase.drop_objection(this);
    endtask
endclass


// ===================================================================
//  TOP-LEVEL TESTBENCH MODULE
// ===================================================================
module tb;

    logic clk;
    logic rst_n;

    initial clk = 0;
    always #5 clk = ~clk;  // 100 MHz system clock

    // Interface — clk and rst_n are top-level ports
    spi_if dut_if (.clk(clk), .rst_n(rst_n));

    // DUT
    spi_slave dut (.spi(dut_if));

    // Reset generation
    initial begin
        rst_n = 1'b0;
        repeat(5) @(posedge clk);
        rst_n = 1'b1;
    end

    // Waveform dump
    initial begin
        $dumpfile("dump.vcd");
        $dumpvars(0, tb);
    end

    // UVM config + run
    initial begin
        uvm_config_db #(virtual spi_if)::set(
            null, "uvm_test_top.env.agent.*", "vif", dut_if);
        run_test("spi_full_test");
    end

endmodule : tb
