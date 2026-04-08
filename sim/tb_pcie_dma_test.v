`timescale 1ns/1ps

module tb_pcie_dma_test;

    reg             clk;
    reg             rst_n;

    // AXIS master input (to DMA RX)
    reg             i_axis_master_tvld;
    wire            o_axis_master_trdy;
    reg [127:0]     i_axis_master_tdata;
    reg [3:0]       i_axis_master_tkeep;
    reg             i_axis_master_tlast;
    reg [7:0]       i_axis_master_tuser;
    wire [2:0]      o_trgt1_radm_pkt_halt;

    // AXIS slave outputs (from DMA TX)
    reg             i_axis_slave0_trdy;
    wire            o_axis_slave0_tvld;
    wire [127:0]    o_axis_slave0_tdata;
    wire            o_axis_slave0_tlast;
    wire            o_axis_slave0_tuser;

    reg             i_axis_slave1_trdy;
    wire            o_axis_slave1_tvld;
    wire [127:0]    o_axis_slave1_tdata;
    wire            o_axis_slave1_tlast;
    wire            o_axis_slave1_tuser;

    reg             i_axis_slave2_trdy;
    wire            o_axis_slave2_tvld;
    wire [127:0]    o_axis_slave2_tdata;
    wire            o_axis_slave2_tlast;
    wire            o_axis_slave2_tuser;

    // APB (unused in this minimal test)
    reg             i_apb_psel;
    reg [8:0]       i_apb_paddr;
    reg [31:0]      i_apb_pwdata;
    reg [3:0]       i_apb_pstrb;
    reg             i_apb_pwrite;
    reg             i_apb_penable;
    wire            o_apb_prdy;
    wire [31:0]     o_apb_prdata;

    wire            o_cross_4kb_boundary;
    reg             i_ddr_init_done;
    wire [27:0]     o_ddr_axi_awaddr;
    wire            o_ddr_axi_awuser_ap;
    wire [3:0]      o_ddr_axi_awuser_id;
    wire [3:0]      o_ddr_axi_awlen;
    reg             i_ddr_axi_awready;
    wire            o_ddr_axi_awvalid;
    wire [127:0]    o_ddr_axi_wdata;
    wire [15:0]     o_ddr_axi_wstrb;
    reg             i_ddr_axi_wready;
    wire [27:0]     o_ddr_axi_araddr;
    wire            o_ddr_axi_aruser_ap;
    wire [3:0]      o_ddr_axi_aruser_id;
    wire [3:0]      o_ddr_axi_arlen;
    reg             i_ddr_axi_arready;
    wire            o_ddr_axi_arvalid;
    reg [127:0]     i_ddr_axi_rdata;
    reg             i_ddr_axi_rvalid;
    wire [31:0]     o_dbg_ddr_wr_addr;
    wire [31:0]     o_dbg_ddr_wr_len;
    wire [31:0]     o_dbg_ddr_rd_addr;
    wire [31:0]     o_dbg_ddr_rd_len;
    wire            o_dbg_ddr_wr_done;
    wire            o_dbg_ddr_rd_done;
    wire            o_dbg_ddr_oob;
    wire            o_dbg_ddr_not_ready;

    // Test vectors
    reg [31:0]      wr_addr32;
    reg [127:0]     wr_data;
    reg [127:0]     rd_data_from_cpld;

    reg             saw_cpld_header;
    reg             got_cpld_data;
    integer         timeout_cnt;

    // DUT
    // Pango 的很多仿真库原语会在内部用到层次引用：GRS_INST.GRSNET
    // 但你的最小 TB 没有提供这个全局实例，因此会触发 vsim-3043 unresolved reference。
    // 这里用 GTP_GRS 提供一个名为 GRS_INST 的实例，确保仿真可编译继续进行。
    GTP_GRS GRS_INST(.GRS_N(1'b1));

    ips2l_pcie_dma #(
        .DEVICE_TYPE     (3'd0),
        .AXIS_SLAVE_NUM  (3),
        .ADDR_WIDTH      (12)
    ) dut (
        .clk                    (clk),
        .rst_n                  (rst_n),
        .i_cfg_pbus_num         (8'h01),
        .i_cfg_pbus_dev_num     (5'h00),
        .i_cfg_max_rd_req_size  (3'd0),
        .i_cfg_max_payload_size (3'd0),

        .i_axis_master_tvld     (i_axis_master_tvld),
        .o_axis_master_trdy     (o_axis_master_trdy),
        .i_axis_master_tdata    (i_axis_master_tdata),
        .i_axis_master_tkeep    (i_axis_master_tkeep),
        .i_axis_master_tlast    (i_axis_master_tlast),
        .i_axis_master_tuser    (i_axis_master_tuser),
        .o_trgt1_radm_pkt_halt  (o_trgt1_radm_pkt_halt),

        .i_axis_slave0_trdy     (i_axis_slave0_trdy),
        .o_axis_slave0_tvld     (o_axis_slave0_tvld),
        .o_axis_slave0_tdata    (o_axis_slave0_tdata),
        .o_axis_slave0_tlast    (o_axis_slave0_tlast),
        .o_axis_slave0_tuser    (o_axis_slave0_tuser),

        .i_axis_slave1_trdy     (i_axis_slave1_trdy),
        .o_axis_slave1_tvld     (o_axis_slave1_tvld),
        .o_axis_slave1_tdata    (o_axis_slave1_tdata),
        .o_axis_slave1_tlast    (o_axis_slave1_tlast),
        .o_axis_slave1_tuser    (o_axis_slave1_tuser),

        .i_axis_slave2_trdy     (i_axis_slave2_trdy),
        .o_axis_slave2_tvld     (o_axis_slave2_tvld),
        .o_axis_slave2_tdata    (o_axis_slave2_tdata),
        .o_axis_slave2_tlast    (o_axis_slave2_tlast),
        .o_axis_slave2_tuser    (o_axis_slave2_tuser),

        .i_cfg_ido_req_en       (1'b0),
        .i_cfg_ido_cpl_en       (1'b0),
        .i_xadm_ph_cdts         (8'hff),
        .i_xadm_pd_cdts         (12'hfff),
        .i_xadm_nph_cdts        (8'hff),
        .i_xadm_npd_cdts        (12'hfff),
        .i_xadm_cplh_cdts       (8'hff),
        .i_xadm_cpld_cdts       (12'hfff),

        .i_apb_psel             (i_apb_psel),
        .i_apb_paddr            (i_apb_paddr),
        .i_apb_pwdata           (i_apb_pwdata),
        .i_apb_pstrb            (i_apb_pstrb),
        .i_apb_pwrite           (i_apb_pwrite),
        .i_apb_penable          (i_apb_penable),
        .o_apb_prdy             (o_apb_prdy),
        .o_apb_prdata           (o_apb_prdata),
        .i_ddr_init_done        (i_ddr_init_done),
        .o_ddr_axi_awaddr       (o_ddr_axi_awaddr),
        .o_ddr_axi_awuser_ap    (o_ddr_axi_awuser_ap),
        .o_ddr_axi_awuser_id    (o_ddr_axi_awuser_id),
        .o_ddr_axi_awlen        (o_ddr_axi_awlen),
        .i_ddr_axi_awready      (i_ddr_axi_awready),
        .o_ddr_axi_awvalid      (o_ddr_axi_awvalid),
        .o_ddr_axi_wdata        (o_ddr_axi_wdata),
        .o_ddr_axi_wstrb        (o_ddr_axi_wstrb),
        .i_ddr_axi_wready       (i_ddr_axi_wready),
        .o_ddr_axi_araddr       (o_ddr_axi_araddr),
        .o_ddr_axi_aruser_ap    (o_ddr_axi_aruser_ap),
        .o_ddr_axi_aruser_id    (o_ddr_axi_aruser_id),
        .o_ddr_axi_arlen        (o_ddr_axi_arlen),
        .i_ddr_axi_arready      (i_ddr_axi_arready),
        .o_ddr_axi_arvalid      (o_ddr_axi_arvalid),
        .i_ddr_axi_rdata        (i_ddr_axi_rdata),
        .i_ddr_axi_rvalid       (i_ddr_axi_rvalid),
        .o_dbg_ddr_wr_addr      (o_dbg_ddr_wr_addr),
        .o_dbg_ddr_wr_len       (o_dbg_ddr_wr_len),
        .o_dbg_ddr_rd_addr      (o_dbg_ddr_rd_addr),
        .o_dbg_ddr_rd_len       (o_dbg_ddr_rd_len),
        .o_dbg_ddr_wr_done      (o_dbg_ddr_wr_done),
        .o_dbg_ddr_rd_done      (o_dbg_ddr_rd_done),
        .o_dbg_ddr_oob          (o_dbg_ddr_oob),
        .o_dbg_ddr_not_ready    (o_dbg_ddr_not_ready),
        .o_cross_4kb_boundary   (o_cross_4kb_boundary)
    );

    // 100MHz
    initial begin
        clk = 1'b0;
        forever #5 clk = ~clk;
    end

    // Capture completion data beat (slave0: header then data)
    always @(posedge clk) begin
        if (!rst_n) begin
            saw_cpld_header <= 1'b0;
            got_cpld_data   <= 1'b0;
            rd_data_from_cpld <= 128'b0;
        end else if (o_axis_slave0_tvld && i_axis_slave0_trdy) begin
            if (!saw_cpld_header) begin
                saw_cpld_header <= 1'b1;
            end else if (!got_cpld_data) begin
                rd_data_from_cpld <= o_axis_slave0_tdata;
                got_cpld_data <= 1'b1;
            end
        end
    end

    // Build a minimal MWR32 header beat.
    function [127:0] build_mwr32_header;
        input [31:0] addr;
        input [9:0]  length_dw;
        begin
            build_mwr32_header = 128'b0;
            build_mwr32_header[31:24] = 8'h40;          // MWR32 (fmt/type)
            build_mwr32_header[9:0]   = length_dw;      // length in DW
            build_mwr32_header[39:32] = 8'hff;          // first/last DW BE
            build_mwr32_header[95:66] = addr[31:2];     // 32-bit address field
        end
    endfunction

    // Build a minimal MRD32 header beat.
    function [127:0] build_mrd32_header;
        input [31:0] addr;
        input [9:0]  length_dw;
        begin
            build_mrd32_header = 128'b0;
            build_mrd32_header[31:24] = 8'h00;          // MRD32 (fmt/type)
            build_mrd32_header[9:0]   = length_dw;
            build_mrd32_header[63:48] = 16'h55aa;       // requester id
            build_mrd32_header[47:40] = 8'h2c;          // tag
            build_mrd32_header[95:66] = addr[31:2];
        end
    endfunction

    task axis_idle;
        begin
            i_axis_master_tvld  = 1'b0;
            i_axis_master_tdata = 128'b0;
            i_axis_master_tkeep = 4'b0000;
            i_axis_master_tlast = 1'b0;
            i_axis_master_tuser = 8'b0;
        end
    endtask

    task send_mwr32_bar0_1beat;
        input [31:0]  addr;
        input [127:0] data;
        begin
            // Header beat
            @(posedge clk);
            i_axis_master_tvld  <= 1'b1;
            i_axis_master_tdata <= build_mwr32_header(addr, 10'd4); // 4DW = 128b
            i_axis_master_tkeep <= 4'b1111;
            i_axis_master_tlast <= 1'b0;
            i_axis_master_tuser <= 8'b0; // BAR0 hit on [5:4]

            // Data beat
            @(posedge clk);
            i_axis_master_tdata <= data;
            i_axis_master_tkeep <= 4'b1111;
            i_axis_master_tlast <= 1'b1;
            i_axis_master_tuser <= 8'b0; // BAR0 hit on [5:4]

            // End
            @(posedge clk);
            axis_idle();
        end
    endtask

    task send_mrd32_bar0;
        input [31:0] addr;
        begin
            @(posedge clk);
            i_axis_master_tvld  <= 1'b1;
            i_axis_master_tdata <= build_mrd32_header(addr, 10'd4);
            i_axis_master_tkeep <= 4'b1111;
            i_axis_master_tlast <= 1'b1;
            i_axis_master_tuser <= 8'b0; // BAR0

            @(posedge clk);
            axis_idle();
        end
    endtask

    initial begin
        // Defaults
        rst_n = 1'b0;
        axis_idle();
        i_axis_slave0_trdy = 1'b1;
        i_axis_slave1_trdy = 1'b1;
        i_axis_slave2_trdy = 1'b1;

        i_apb_psel   = 1'b0;
        i_apb_paddr  = 9'b0;
        i_apb_pwdata = 32'b0;
        i_apb_pstrb  = 4'b0;
        i_apb_pwrite = 1'b0;
        i_apb_penable= 1'b0;
        i_ddr_init_done = 1'b1;
        i_ddr_axi_awready = 1'b1;
        i_ddr_axi_wready = 1'b1;
        i_ddr_axi_arready = 1'b1;
        i_ddr_axi_rdata = 128'h0;
        i_ddr_axi_rvalid = 1'b0;

        wr_addr32 = 32'h0000_0040;
        // Use byte-symmetric pattern to avoid endian ambiguity in this minimal test.
        wr_data   = 128'hA5A5A5A5_A5A5A5A5_A5A5A5A5_A5A5A5A5;

        // Reset
        repeat (10) @(posedge clk);
        rst_n = 1'b1;
        repeat (5) @(posedge clk);

        // 1) Host writes BAR0 (MWR32)
        send_mwr32_bar0_1beat(wr_addr32, wr_data);
        repeat (20) @(posedge clk);

        // 2) Host reads BAR0 (MRD32), expect CPLD data on slave0
        send_mrd32_bar0(wr_addr32);

        timeout_cnt = 0;
        while (!got_cpld_data && timeout_cnt < 5000) begin
            @(posedge clk);
            timeout_cnt = timeout_cnt + 1;
        end

        if (!got_cpld_data) begin
            $display("[TB][FAIL] Timeout waiting for CPLD data.");
            $finish;
        end

        if (rd_data_from_cpld === wr_data) begin
            $display("[TB][PASS] Readback matches write data.");
        end else begin
            $display("[TB][FAIL] Data mismatch.");
            $display("  Write = 0x%032h", wr_data);
            $display("  Read  = 0x%032h", rd_data_from_cpld);
        end

        repeat (20) @(posedge clk);
        $finish;
    end

endmodule