//pango参考例程
//基于官方demo修改
module pcie_dma_test (
	input					button_rst_n,	// 

	// PCIE interface
	input					ref_clk_p,		// 输入参考时钟 
	input					ref_clk_n,		// 
	input					perst_n,		//pcie复位
	input		[1:0]		rxn,			//pcie接收
	input		[1:0]		rxp,			//
	output wire	[1:0]		txn,			//pcie发送
	output wire	[1:0]		txp,			// 
	// DDR3 interface
	output                  ddr3_cs_n,
	output                  ddr3_reset_n,
	output                  ddr3_ck_p,
	output                  ddr3_ck_n,
	output                  ddr3_cke,
	output                  ddr3_ras_n,
	output                  ddr3_cas_n,
	output                  ddr3_we_n,
	output                  ddr3_odt,
	output      [14:0]      ddr3_addr,
	output      [2:0]       ddr3_ba,
	inout       [1:0]       ddr3_dqs_p,
	inout       [1:0]       ddr3_dqs_n,
	inout       [15:0]      ddr3_dq,
	output      [1:0]       ddr3_dm,

	// LED signals
	output reg				ref_led,    
	output reg				pclk_led
);

localparam DEVICE_TYPE = 3'b000;			// @IPC enum 3'b000, 3'b001, 3'b100
localparam AXIS_SLAVE_NUM = 3;				// @IPC enum 1 2 3

// Test unit mode signals
wire			pcie_cfg_ctrl_en;			
wire			axis_master_tready_cfg;		

wire			cfg_axis_slave0_tvalid;		
wire	[127:0]	cfg_axis_slave0_tdata;		
wire			cfg_axis_slave0_tlast;		
wire			cfg_axis_slave0_tuser;		

// For mux
wire			axis_master_tready_mem;		
wire			axis_master_tvalid_mem;		
wire	[127:0]	axis_master_tdata_mem;		
wire	[3:0]	axis_master_tkeep_mem;		
											
wire			axis_master_tlast_mem;		
wire	[7:0]	axis_master_tuser_mem;		

wire			cross_4kb_boundary;			

wire			dma_axis_slave0_tvalid;		
wire	[127:0]	dma_axis_slave0_tdata;		
wire			dma_axis_slave0_tlast;		
wire			dma_axis_slave0_tuser;		

// Reset debounce and sync
wire			sync_button_rst_n; 			
wire            sync_perst_n;
wire			ref_core_rst_n;				
wire			s_pclk_rstn;				

// Internal signal
wire			pclk_div2;  	// 用户时钟，x2 5gt/s时，为125MHZ 2.5gt/s时为62.5
wire			pclk;			// 用户时钟，x2 5gt/s时，为125MHZ 2.5gt/s时为62.5			
wire			ref_clk; 					
wire			core_rst_n;					

wire			axis_master_tvalid;
wire			axis_master_tready;
wire	[127:0]	axis_master_tdata;
wire	[3:0]	axis_master_tkeep;
wire			axis_master_tlast;
wire	[7:0]	axis_master_tuser;

// AXI4-Stream slave 0 interface
wire			axis_slave0_tready;
wire			axis_slave0_tvalid;
wire	[127:0]	axis_slave0_tdata;
wire			axis_slave0_tlast;
wire			axis_slave0_tuser;
// AXI4-Stream slave 1 interface
wire			axis_slave1_tready;
wire			axis_slave1_tvalid;
wire	[127:0]	axis_slave1_tdata;
wire			axis_slave1_tlast;
wire			axis_slave1_tuser;
// AXI4-Stream slave 2 interface
wire			axis_slave2_tready;
wire			axis_slave2_tvalid;
wire	[127:0]	axis_slave2_tdata;
wire			axis_slave2_tlast;
wire			axis_slave2_tuser;

wire	[7:0]	cfg_pbus_num;			
wire	[4:0]	cfg_pbus_dev_num; 		
wire	[2:0]	cfg_max_rd_req_size;	
wire	[2:0]	cfg_max_payload_size;	
wire			cfg_rcb;				

wire			cfg_ido_req_en;			
wire			cfg_ido_cpl_en;			
wire	[7:0]	xadm_ph_cdts;			
wire	[11:0]	xadm_pd_cdts;			
wire	[7:0]	xadm_nph_cdts;			
wire	[11:0]	xadm_npd_cdts;			
wire	[7:0]	xadm_cplh_cdts;			
wire	[11:0]	xadm_cpld_cdts;			
// DDR3 interface and debug
wire            ddr_init_done;
wire [27:0]     ddr_axi_awaddr;
wire            ddr_axi_awuser_ap;
wire [3:0]      ddr_axi_awuser_id;
wire [3:0]      ddr_axi_awlen;
wire            ddr_axi_awready;
wire            ddr_axi_awvalid;
wire [127:0]    ddr_axi_wdata;
wire [15:0]     ddr_axi_wstrb;
wire            ddr_axi_wready;
wire [27:0]     ddr_axi_araddr;
wire            ddr_axi_aruser_ap;
wire [3:0]      ddr_axi_aruser_id;
wire [3:0]      ddr_axi_arlen;
wire            ddr_axi_arready;
wire            ddr_axi_arvalid;
wire [127:0]    ddr_axi_rdata;
wire            ddr_axi_rvalid;
wire [31:0]     dbg_ddr_wr_addr;
wire [31:0]     dbg_ddr_wr_len;
wire [31:0]     dbg_ddr_rd_addr;
wire [31:0]     dbg_ddr_rd_len;
wire            dbg_ddr_wr_done;
wire            dbg_ddr_rd_done;
wire            dbg_ddr_oob;
wire            dbg_ddr_not_ready;

wire	[4:0]	smlh_ltssm_state;//link状态机

// Led lights up signal
reg		[22:0]	ref_led_cnt;		
reg		[26:0]	pclk_led_cnt;		
wire			smlh_link_up; 	
wire			rdlh_link_up; 	

// Uart to APB 32bits
wire			uart_p_sel;			
wire	[3:0]	uart_p_strb;		
wire	[15:0]	uart_p_addr;		
wire	[31:0]	uart_p_wdata;		
wire			uart_p_ce;			
wire			uart_p_we;			
wire			uart_p_rdy;			
wire	[31:0]	uart_p_rdata;		

// APB signal
wire	[3:0]	p_strb; 			
wire	[15:0]	p_addr; 			
wire	[31:0]	p_wdata; 			
wire			p_ce; 				
wire			p_we; 				

// APB MUX signal
// 0~5: HSSTLP 6: Reserved 7: PCIe
// 8: config
// 9: DMA
wire			p_sel_pcie;			
wire			p_sel_cfg;			
wire			p_sel_dma;			

wire	[31:0]	p_rdata_pcie;		
wire	[31:0]	p_rdata_cfg;		
wire	[31:0]	p_rdata_dma;		

wire			p_rdy_pcie;			
wire			p_rdy_cfg;			
wire			p_rdy_dma;			

assign cfg_ido_req_en	=	1'b0;	
assign cfg_ido_cpl_en	=	1'b0;	
assign xadm_ph_cdts		=	8'b0;	
assign xadm_pd_cdts		=	12'b0;	
assign xadm_nph_cdts	=	8'b0;	
assign xadm_npd_cdts	=	12'b0;	
assign xadm_cplh_cdts	=	8'b0;	
assign xadm_cpld_cdts	=	12'b0;	

// Rst debounce
hsst_rst_cross_sync_v1_0 #(
	.RST_CNTR_VALUE		(16'hC000)
) u_refclk_buttonrstn_debounce (
	.clk				(ref_clk),			
	.rstn_in			(button_rst_n), 	
	.rstn_out			(sync_button_rst_n) 
);

hsst_rst_cross_sync_v1_0 #(
	.RST_CNTR_VALUE		(16'hC000)
) u_refclk_perstn_debounce (
	.clk				(ref_clk), 			
	.rstn_in			(perst_n),			
	.rstn_out			(sync_perst_n)		
);

hsst_rst_sync_v1_0  u_ref_core_rstn_sync (
	.clk				(ref_clk), 			
	.rst_n				(core_rst_n),		
	.sig_async			(1'b1),
	.sig_synced			(ref_core_rst_n)	
);

hsst_rst_sync_v1_0  u_pclk_core_rstn_sync (
	.clk				(pclk),				
	.rst_n				(core_rst_n),		
	.sig_async			(1'b1),
	.sig_synced			(s_pclk_rstn)		
);

// Clk led
always @(posedge ref_clk or negedge sync_perst_n) begin
	if (!sync_perst_n) begin
		ref_led_cnt <= 23'd0;
		ref_led <= 1'b1;
	end else if (smlh_link_up & rdlh_link_up) begin
		ref_led_cnt <= ref_led_cnt + 23'd1;
		if(&ref_led_cnt)
			ref_led <= ~ref_led;
	end
end

always @(posedge pclk or negedge s_pclk_rstn) begin
	if (!s_pclk_rstn) begin
		pclk_led_cnt <= 27'd0;
		pclk_led <= 1'b1;
	end else if (smlh_link_up & rdlh_link_up) begin
		pclk_led_cnt <= pclk_led_cnt + 27'd1;
		if(&pclk_led_cnt)
			pclk_led <= ~pclk_led;
	end
end

// UART TO APB
pgr_uart2apb_top_32bit #(
	.CLK_DIV_P		(16'd145)
) u_uart2apb_top (
	.clk			(ref_clk),					
	.rst_n			(ref_core_rst_n),			
	.txd			(txd),						
	.rxd			(rxd),						
	.p_sel			(uart_p_sel),				
	.p_strb			(uart_p_strb),				
	.p_addr			(uart_p_addr),				
	.p_wdata		(uart_p_wdata),				
	.p_ce			(uart_p_ce),				
	.p_we			(uart_p_we),				
	.p_rdy			(uart_p_rdy),				
	.p_rdata		(uart_p_rdata)				
);

// APB MUX
ips2l_expd_apb_mux u_ips2l_pcie_expd_apb_mux (
	// From ref_clk domain
	.i_uart_clk				(ref_clk),			
	.i_uart_rst_n			(ref_core_rst_n),	
	.i_uart_p_sel			(uart_p_sel),		
	.i_uart_p_strb			(uart_p_strb),		
	.i_uart_p_addr			(uart_p_addr),		
	.i_uart_p_wdata			(uart_p_wdata),		
	.i_uart_p_ce			(uart_p_ce),		
	.i_uart_p_we			(uart_p_we),		
	.o_uart_p_rdy			(uart_p_rdy),		
	.o_uart_p_rdata			(uart_p_rdata),		
	// To pclk_div2 clock domain
	.i_pclk_div2_clk		(pclk_div2),		
	.i_pclk_div2_rst_n		(core_rst_n),		

	.o_pclk_div2_p_strb		(p_strb),			
	.o_pclk_div2_p_addr		(p_addr),			
	.o_pclk_div2_p_wdata	(p_wdata),			
	.o_pclk_div2_p_ce		(p_ce),				
	.o_pclk_div2_p_we		(p_we),				

	// To PCIe
	.o_pcie_p_sel			(p_sel_pcie),		
	.i_pcie_p_rdy			(p_rdy_pcie),		
	.i_pcie_p_rdata			(p_rdata_pcie),		

	// To DMA
	.o_dma_p_sel			(p_sel_dma),		
	.i_dma_p_rdy			(p_rdy_dma),		
	.i_dma_p_rdata			(p_rdata_dma),		

	// To config
	.o_cfg_p_sel			(p_sel_cfg),		
	.i_cfg_p_rdy			(p_rdy_cfg),		
	.i_cfg_p_rdata			(p_rdata_cfg)		
);

// DMA CTRL      BASE ADDR = 0x8000
ips2l_pcie_dma #(
	.DEVICE_TYPE			(DEVICE_TYPE),
	.AXIS_SLAVE_NUM			(AXIS_SLAVE_NUM)
) u_ips2l_pcie_dma (
	.clk					(pclk_div2),				
	.rst_n					(core_rst_n),				

	// Num
	.i_cfg_pbus_num			(cfg_pbus_num),				
	.i_cfg_pbus_dev_num		(cfg_pbus_dev_num),			
	.i_cfg_max_rd_req_size	(cfg_max_rd_req_size),		
	.i_cfg_max_payload_size	(cfg_max_payload_size),		

	// AXI4-Stream master interface
	.i_axis_master_tvld		(axis_master_tvalid_mem),	
	.o_axis_master_trdy		(axis_master_tready_mem),	
	.i_axis_master_tdata	(axis_master_tdata_mem),	
	.i_axis_master_tkeep	(axis_master_tkeep_mem),	
														
	.i_axis_master_tlast	(axis_master_tlast_mem),	
	.i_axis_master_tuser	(axis_master_tuser_mem),	

	// AXI4-Stream slave0 interface
	.i_axis_slave0_trdy		(axis_slave0_tready),		
	.o_axis_slave0_tvld		(dma_axis_slave0_tvalid),	
	.o_axis_slave0_tdata	(dma_axis_slave0_tdata),	
	.o_axis_slave0_tlast	(dma_axis_slave0_tlast),	
	.o_axis_slave0_tuser	(dma_axis_slave0_tuser),	

	// AXI4-Stream slave1 interface
	.i_axis_slave1_trdy		(axis_slave1_tready),		
	.o_axis_slave1_tvld		(axis_slave1_tvalid),		
	.o_axis_slave1_tdata	(axis_slave1_tdata),		
	.o_axis_slave1_tlast	(axis_slave1_tlast),		
	.o_axis_slave1_tuser	(axis_slave1_tuser),		

	// AXI4-Stream slave2 interface
	.i_axis_slave2_trdy		(axis_slave2_tready),		
	.o_axis_slave2_tvld		(axis_slave2_tvalid),		
	.o_axis_slave2_tdata	(axis_slave2_tdata),		
	.o_axis_slave2_tlast	(axis_slave2_tlast),		
	.o_axis_slave2_tuser	(axis_slave2_tuser),		

	// From pcie
	.i_cfg_ido_req_en		(cfg_ido_req_en),			
	.i_cfg_ido_cpl_en		(cfg_ido_cpl_en),			
	.i_xadm_ph_cdts			(xadm_ph_cdts),				
	.i_xadm_pd_cdts			(xadm_pd_cdts),				
	.i_xadm_nph_cdts		(xadm_nph_cdts),			
	.i_xadm_npd_cdts		(xadm_npd_cdts),			
	.i_xadm_cplh_cdts		(xadm_cplh_cdts),			
	.i_xadm_cpld_cdts		(xadm_cpld_cdts),			

	// APB interface
	.i_apb_psel				(p_sel_dma),				
	.i_apb_paddr			(p_addr[8:0]),				
	.i_apb_pwdata			(p_wdata),					
	.i_apb_pstrb			(p_strb),					
	.i_apb_pwrite			(p_we),						
	.i_apb_penable			(p_ce),						
	.o_apb_prdy				(p_rdy_dma),				
	.o_apb_prdata			(p_rdata_dma),				
	.i_ddr_init_done        (ddr_init_done           ),
	.o_ddr_axi_awaddr       (ddr_axi_awaddr          ),
	.o_ddr_axi_awuser_ap    (ddr_axi_awuser_ap       ),
	.o_ddr_axi_awuser_id    (ddr_axi_awuser_id       ),
	.o_ddr_axi_awlen        (ddr_axi_awlen           ),
	.i_ddr_axi_awready      (ddr_axi_awready         ),
	.o_ddr_axi_awvalid      (ddr_axi_awvalid         ),
	.o_ddr_axi_wdata        (ddr_axi_wdata           ),
	.o_ddr_axi_wstrb        (ddr_axi_wstrb           ),
	.i_ddr_axi_wready       (ddr_axi_wready          ),
	.o_ddr_axi_araddr       (ddr_axi_araddr          ),
	.o_ddr_axi_aruser_ap    (ddr_axi_aruser_ap       ),
	.o_ddr_axi_aruser_id    (ddr_axi_aruser_id       ),
	.o_ddr_axi_arlen        (ddr_axi_arlen           ),
	.i_ddr_axi_arready      (ddr_axi_arready         ),
	.o_ddr_axi_arvalid      (ddr_axi_arvalid         ),
	.i_ddr_axi_rdata        (ddr_axi_rdata           ),
	.i_ddr_axi_rvalid       (ddr_axi_rvalid          ),
	.o_dbg_ddr_wr_addr      (dbg_ddr_wr_addr         ),
	.o_dbg_ddr_wr_len       (dbg_ddr_wr_len          ),
	.o_dbg_ddr_rd_addr      (dbg_ddr_rd_addr         ),
	.o_dbg_ddr_rd_len       (dbg_ddr_rd_len          ),
	.o_dbg_ddr_wr_done      (dbg_ddr_wr_done         ),
	.o_dbg_ddr_rd_done      (dbg_ddr_rd_done         ),
	.o_dbg_ddr_oob          (dbg_ddr_oob             ),
	.o_dbg_ddr_not_ready    (dbg_ddr_not_ready       ),
	.o_cross_4kb_boundary	(cross_4kb_boundary)		//4k边界
);

DDR3 u_ddr3 (
    .ref_clk                (ref_clk                 ),
    .resetn                 (sync_perst_n            ),
    .core_clk               (                       ),
    .pll_lock               (                       ),
    .phy_pll_lock           (                       ),
    .gpll_lock              (                       ),
    .rst_gpll_lock          (                       ),
    .ddrphy_cpd_lock        (                       ),
    .ddr_init_done          (ddr_init_done           ),
    .axi_awaddr             (ddr_axi_awaddr          ),
    .axi_awuser_ap          (ddr_axi_awuser_ap       ),
    .axi_awuser_id          (ddr_axi_awuser_id       ),
    .axi_awlen              (ddr_axi_awlen           ),
    .axi_awready            (ddr_axi_awready         ),
    .axi_awvalid            (ddr_axi_awvalid         ),
    .axi_wdata              (ddr_axi_wdata           ),
    .axi_wstrb              (ddr_axi_wstrb           ),
    .axi_wready             (ddr_axi_wready          ),
    .axi_wusero_id          (                       ),
    .axi_wusero_last        (                       ),
    .axi_araddr             (ddr_axi_araddr          ),
    .axi_aruser_ap          (ddr_axi_aruser_ap       ),
    .axi_aruser_id          (ddr_axi_aruser_id       ),
    .axi_arlen              (ddr_axi_arlen           ),
    .axi_arready            (ddr_axi_arready         ),
    .axi_arvalid            (ddr_axi_arvalid         ),
    .axi_rdata              (ddr_axi_rdata           ),
    .axi_rid                (                       ),
    .axi_rlast              (                       ),
    .axi_rvalid             (ddr_axi_rvalid          ),
    .apb_clk                (pclk_div2               ),
    .apb_rst_n              (core_rst_n              ),
    .apb_sel                (1'b0                    ),
    .apb_enable             (1'b0                    ),
    .apb_addr               (8'b0                    ),
    .apb_write              (1'b0                    ),
    .apb_ready              (                       ),
    .apb_wdata              (16'b0                   ),
    .apb_rdata              (                       ),
    .mem_cs_n               (ddr3_cs_n               ),
    .mem_rst_n              (ddr3_reset_n            ),
    .mem_ck                 (ddr3_ck_p               ),
    .mem_ck_n               (ddr3_ck_n               ),
    .mem_cke                (ddr3_cke                ),
    .mem_ras_n              (ddr3_ras_n              ),
    .mem_cas_n              (ddr3_cas_n              ),
    .mem_we_n               (ddr3_we_n               ),
    .mem_odt                (ddr3_odt                ),
    .mem_a                  (ddr3_addr               ),
    .mem_ba                 (ddr3_ba                 ),
    .mem_dqs                (ddr3_dqs_p              ),
    .mem_dqs_n              (ddr3_dqs_n              ),
    .mem_dq                 (ddr3_dq                 ),
    .mem_dm                 (ddr3_dm                 ),
    .dbg_gate_start         (1'b0                    ),
    .dbg_cpd_start          (1'b0                    ),
    .dbg_ddrphy_rst_n       (1'b1                    ),
    .dbg_gpll_scan_rst      (1'b0                    ),
    .samp_position_dyn_adj  (1'b0                    ),
    .init_samp_position_even(16'b0                   ),
    .init_samp_position_odd (16'b0                   ),
    .wrcal_position_dyn_adj (1'b0                    ),
    .init_wrcal_position    (16'b0                   ),
    .force_read_clk_ctrl    (1'b0                    ),
    .init_slip_step         (8'b0                    ),
    .init_read_clk_ctrl     (6'b0                    ),
    .debug_calib_ctrl       (                       ),
    .dbg_slice_status       (                       ),
    .dbg_slice_state        (                       ),
    .debug_data             (                       ),
    .dbg_dll_upd_state      (                       ),
    .debug_gpll_dps_phase   (                       ),
    .dbg_rst_dps_state      (                       ),
    .dbg_tran_err_rst_cnt   (                       ),
    .dbg_ddrphy_init_fail   (                       ),
    .debug_cpd_offset_adj   (1'b0                    ),
    .debug_cpd_offset_dir   (1'b0                    ),
    .debug_cpd_offset       (10'b0                   ),
    .debug_dps_cnt_dir0     (                       ),
    .debug_dps_cnt_dir1     (                       ),
    .ck_dly_en              (1'b0                    ),
    .init_ck_dly_step       (8'b0                    ),
    .ck_dly_set_bin         (                       ),
    .align_error            (                       ),
    .debug_rst_state        (                       ),
    .debug_cpd_state        (                       )
);

// CFG CTRL
generate
	if (DEVICE_TYPE == 3'd4) begin:rc
	//CFG TLP TX RX     BASE ADDR = 0x9000
		pcie_cfg_ctrl u_pcie_cfg_ctrl (
			//from APB
			.pclk_div2				(pclk_div2),				//125mhz    x2 5gt/s
			.apb_rst_n				(core_rst_n),				
			.p_sel					(p_sel_cfg),				
			.p_strb					(p_strb),					
			.p_addr					(p_addr[7:0]),				
			.p_wdata				(p_wdata),					
			.p_ce					(p_ce),						
			.p_we					(p_we),						
			.p_rdy					(p_rdy_cfg),				
			.p_rdata				(p_rdata_cfg),				
			.pcie_cfg_ctrl_en		(pcie_cfg_ctrl_en),			

			//To PCIE ctrl
			.axis_slave_tready		(axis_slave0_tready),		
			.axis_slave_tvalid		(cfg_axis_slave0_tvalid),	
			.axis_slave_tlast		(cfg_axis_slave0_tlast),	
			.axis_slave_tuser		(cfg_axis_slave0_tuser),	
			.axis_slave_tdata		(cfg_axis_slave0_tdata),	

			.axis_master_tready		(axis_master_tready_cfg),	
			.axis_master_tvalid		(axis_master_tvalid),		
			.axis_master_tlast		(axis_master_tlast),		

			.axis_master_tkeep		(axis_master_tkeep),		
																

			.axis_master_tdata		(axis_master_tdata)			
		);

		// Logic mux
		assign axis_slave0_tvalid      = pcie_cfg_ctrl_en ? cfg_axis_slave0_tvalid  : dma_axis_slave0_tvalid;
		assign axis_slave0_tlast       = pcie_cfg_ctrl_en ? cfg_axis_slave0_tlast   : dma_axis_slave0_tlast;
		assign axis_slave0_tuser       = pcie_cfg_ctrl_en ? cfg_axis_slave0_tuser   : dma_axis_slave0_tuser;
		assign axis_slave0_tdata       = pcie_cfg_ctrl_en ? cfg_axis_slave0_tdata   : dma_axis_slave0_tdata;

		assign axis_master_tvalid_mem  = pcie_cfg_ctrl_en ? 1'b0                    : axis_master_tvalid;
		assign axis_master_tdata_mem   = pcie_cfg_ctrl_en ? 128'b0                  : axis_master_tdata;
		assign axis_master_tkeep_mem   = pcie_cfg_ctrl_en ? 4'b0                    : axis_master_tkeep;
		assign axis_master_tlast_mem   = pcie_cfg_ctrl_en ? 1'b0                    : axis_master_tlast;
		assign axis_master_tuser_mem   = pcie_cfg_ctrl_en ? 8'b0                    : axis_master_tuser;

		assign axis_master_tready      = pcie_cfg_ctrl_en ? axis_master_tready_cfg  : axis_master_tready_mem;
	end else begin:ep
		assign p_rdy_cfg               = 1'b0;
		assign p_rdata_cfg             = 32'b0;

		assign axis_slave0_tvalid      = dma_axis_slave0_tvalid;
		assign axis_slave0_tlast       = dma_axis_slave0_tlast;
		assign axis_slave0_tuser       = dma_axis_slave0_tuser;
		assign axis_slave0_tdata       = dma_axis_slave0_tdata;

		assign axis_master_tvalid_mem  = axis_master_tvalid;
		assign axis_master_tdata_mem   = axis_master_tdata;
		assign axis_master_tkeep_mem   = axis_master_tkeep;
		assign axis_master_tlast_mem   = axis_master_tlast;
		assign axis_master_tuser_mem   = axis_master_tuser;

		assign axis_master_tready      = axis_master_tready_mem;
	end
endgenerate

// PCIe IP TOP : HSSTLP : 0x0000~6000 PCIe BASE ADDR : 0x7000
pcie_test u_ips2l_pcie_wrap (
	.button_rst_n				(sync_button_rst_n),	
	.power_up_rst_n				(sync_perst_n),			
	.perst_n					(sync_perst_n),			

	// The clock and reset signals
	.pclk						(pclk),					
	.pclk_div2					(pclk_div2),			
	.ref_clk					(ref_clk),				
	.ref_clk_n					(ref_clk_n),			
	.ref_clk_p					(ref_clk_p),			
	.core_rst_n					(core_rst_n),			

	// APB interface to DBI config
	.p_sel						(p_sel_pcie),			
	.p_strb						(uart_p_strb),			
	.p_addr						(uart_p_addr),			
	.p_wdata					(uart_p_wdata),			
	.p_ce						(uart_p_ce),			
	.p_we						(uart_p_we),			
	.p_rdy						(p_rdy_pcie),			
	.p_rdata					(p_rdata_pcie),			

	// PHY diff signals
	.rxn						(rxn),					
	.rxp						(rxp),					
	.txn						(txn),					
	.txp						(txp),					
	.pcs_nearend_loop			({4{1'b0}}),			
	.pma_nearend_ploop			({4{1'b0}}),			
	.pma_nearend_sloop			({4{1'b0}}),			

	// AXI4-Stream master interface
	.axis_master_tvalid			(axis_master_tvalid),	
	.axis_master_tready			(axis_master_tready),	
	.axis_master_tdata			(axis_master_tdata),	
	.axis_master_tkeep			(axis_master_tkeep),	
														
	.axis_master_tlast			(axis_master_tlast),	
	.axis_master_tuser			(axis_master_tuser),	

	// AXI4-Stream slave 0 interface
	.axis_slave0_tready			(axis_slave0_tready),	
	.axis_slave0_tvalid			(axis_slave0_tvalid),	
	.axis_slave0_tdata			(axis_slave0_tdata),	
	.axis_slave0_tlast			(axis_slave0_tlast),	
	.axis_slave0_tuser			(axis_slave0_tuser),	

	// AXI4-Stream slave 1 interface
	.axis_slave1_tready			(axis_slave1_tready),	
	.axis_slave1_tvalid			(axis_slave1_tvalid),	
	.axis_slave1_tdata			(axis_slave1_tdata),	
	.axis_slave1_tlast			(axis_slave1_tlast),	
	.axis_slave1_tuser			(axis_slave1_tuser),	

	// AXI4-Stream slave 2 interface
	.axis_slave2_tready			(axis_slave2_tready),	
	.axis_slave2_tvalid			(axis_slave2_tvalid),	
	.axis_slave2_tdata			(axis_slave2_tdata),	
	.axis_slave2_tlast			(axis_slave2_tlast),	
	.axis_slave2_tuser			(axis_slave2_tuser),	

	.pm_xtlh_block_tlp			(),						

	.cfg_send_cor_err_mux		(),						
	.cfg_send_nf_err_mux		(),						
	.cfg_send_f_err_mux			(),						
	.cfg_sys_err_rc				(),						
	.cfg_aer_rc_err_mux			(),						

	// The radm timeout
	.radm_cpl_timeout			(),						

	// Configuration signals
	.cfg_max_rd_req_size		(cfg_max_rd_req_size),	
	.cfg_bus_master_en			(),						
	.cfg_max_payload_size		(cfg_max_payload_size),	
	.cfg_ext_tag_en				(),						
	.cfg_rcb					(cfg_rcb),				
	.cfg_mem_space_en			(),						
	.cfg_pm_no_soft_rst			(),						
	.cfg_crs_sw_vis_en			(),						
	.cfg_no_snoop_en			(),						
	.cfg_relax_order_en			(),						
	.cfg_tph_req_en				(),						
	.cfg_pf_tph_st_mode			(),						
	.rbar_ctrl_update			(),						
	.cfg_atomic_req_en			(),						

	.cfg_pbus_num				(cfg_pbus_num),			
	.cfg_pbus_dev_num			(cfg_pbus_dev_num),		

	// Debug signals
	.radm_idle					(),						
	.radm_q_not_empty			(),						
	.radm_qoverflow				(),						
	.diag_ctrl_bus				(2'b0),					
	.cfg_link_auto_bw_mux		(),						
	.cfg_bw_mgt_mux				(),						
	.cfg_pme_mux				(),						
	.app_ras_des_sd_hold_ltssm	(1'b0),					
	.app_ras_des_tba_ctrl		(2'b0),					

	.dyn_debug_info_sel			(4'b0),					
	.debug_info_mux				(),

	// System signal
	.smlh_link_up				(smlh_link_up),			//link状态
	.rdlh_link_up				(rdlh_link_up),			//link状态
	.smlh_ltssm_state			(smlh_ltssm_state)
);

endmodule
