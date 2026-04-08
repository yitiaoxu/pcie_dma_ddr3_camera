module ips2l_pcie_dma_bar0_ddr_bridge #(
    parameter ADDR_WIDTH = 9,
    parameter DDR_TEST_BASE = 32'h0100_0000,
    parameter DDR_TEST_SIZE = 32'h0010_0000
)(
    input                       clk,
    input                       rst_n,
    input                       i_ddr_init_done,
    input                       i_wr_en,
    input   [ADDR_WIDTH-1:0]    i_wr_addr,
    input   [127:0]             i_wr_data,
    input   [15:0]              i_wr_be,
    input                       i_rd_req,
    input   [ADDR_WIDTH-1:0]    i_rd_addr,
    output  reg [127:0]         o_rd_data,
    output  reg                 o_rd_data_vld,
    output  reg [27:0]          o_axi_awaddr,
    output  reg                 o_axi_awuser_ap,
    output  reg [3:0]           o_axi_awuser_id,
    output  reg [3:0]           o_axi_awlen,
    input                       i_axi_awready,
    output  reg                 o_axi_awvalid,
    output  reg [127:0]         o_axi_wdata,
    output  reg [15:0]          o_axi_wstrb,
    input                       i_axi_wready,
    output  reg [27:0]          o_axi_araddr,
    output  reg                 o_axi_aruser_ap,
    output  reg [3:0]           o_axi_aruser_id,
    output  reg [3:0]           o_axi_arlen,
    input                       i_axi_arready,
    output  reg                 o_axi_arvalid,
    input   [127:0]             i_axi_rdata,
    input                       i_axi_rvalid,
    output  reg [31:0]          o_dbg_wr_addr,
    output  reg [31:0]          o_dbg_wr_len,
    output  reg [31:0]          o_dbg_rd_addr,
    output  reg [31:0]          o_dbg_rd_len,
    output  reg                 o_dbg_wr_done,
    output  reg                 o_dbg_rd_done,
    output  reg                 o_dbg_oob,
    output  reg                 o_dbg_not_ready
);

wire [31:0] wr_addr_byte = DDR_TEST_BASE + {i_wr_addr, 4'b0};
wire [31:0] rd_addr_byte = DDR_TEST_BASE + {i_rd_addr, 4'b0};
wire wr_oob = (wr_addr_byte < DDR_TEST_BASE) || ((wr_addr_byte + 32'd16) > (DDR_TEST_BASE + DDR_TEST_SIZE));
wire rd_oob = (rd_addr_byte < DDR_TEST_BASE) || ((rd_addr_byte + 32'd16) > (DDR_TEST_BASE + DDR_TEST_SIZE));
localparam S_IDLE = 2'd0;
localparam S_WR_WAIT = 2'd1;
localparam S_RD_WAIT_DATA = 2'd2;
reg [1:0] state;
reg wr_aw_done;
reg wr_w_done;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        o_axi_awaddr     <= 28'b0;
        o_axi_awuser_ap  <= 1'b0;
        o_axi_awuser_id  <= 4'b0;
        o_axi_awlen      <= 4'b0;
        o_axi_awvalid    <= 1'b0;
        o_axi_wdata      <= 128'b0;
        o_axi_wstrb      <= 16'b0;
        o_axi_araddr     <= 28'b0;
        o_axi_aruser_ap  <= 1'b0;
        o_axi_aruser_id  <= 4'b0;
        o_axi_arlen      <= 4'b0;
        o_axi_arvalid    <= 1'b0;
        o_rd_data        <= 128'b0;
        o_rd_data_vld    <= 1'b0;
        o_dbg_wr_addr    <= 32'b0;
        o_dbg_wr_len     <= 32'b0;
        o_dbg_rd_addr    <= 32'b0;
        o_dbg_rd_len     <= 32'b0;
        o_dbg_wr_done    <= 1'b0;
        o_dbg_rd_done    <= 1'b0;
        o_dbg_oob        <= 1'b0;
        o_dbg_not_ready  <= 1'b0;
        state            <= S_IDLE;
        wr_aw_done       <= 1'b0;
        wr_w_done        <= 1'b0;
    end else begin
        o_dbg_wr_done <= 1'b0;
        o_dbg_rd_done <= 1'b0;
        o_rd_data_vld <= 1'b0;
        o_dbg_oob <= 1'b0;
        o_dbg_not_ready <= 1'b0;
        case (state)
            S_IDLE: begin
                if (i_wr_en) begin
                    o_dbg_wr_addr <= wr_addr_byte;
                    o_dbg_wr_len <= 32'd16;
                    if (!i_ddr_init_done) begin
                        o_dbg_not_ready <= 1'b1;
                    end else if (wr_oob) begin
                        o_dbg_oob <= 1'b1;
                    end else begin
                        o_axi_awaddr <= wr_addr_byte[27:0];
                        o_axi_awlen <= 4'd0;
                        o_axi_awuser_ap <= 1'b0;
                        o_axi_awuser_id <= 4'b0;
                        o_axi_wdata <= i_wr_data;
                        o_axi_wstrb <= i_wr_be;
                        o_axi_awvalid <= 1'b1;
                        wr_aw_done <= 1'b0;
                        wr_w_done <= 1'b0;
                        state <= S_WR_WAIT;
                    end
                end else if (i_rd_req) begin
                    o_dbg_rd_addr <= rd_addr_byte;
                    o_dbg_rd_len <= 32'd16;
                    if (!i_ddr_init_done) begin
                        o_dbg_not_ready <= 1'b1;
                    end else if (rd_oob) begin
                        o_dbg_oob <= 1'b1;
                    end else begin
                        o_axi_araddr <= rd_addr_byte[27:0];
                        o_axi_arlen <= 4'd0;
                        o_axi_aruser_ap <= 1'b0;
                        o_axi_aruser_id <= 4'b0;
                        o_axi_arvalid <= 1'b1;
                        state <= S_RD_WAIT_DATA;
                    end
                end
            end
            S_WR_WAIT: begin
                if (o_axi_awvalid && i_axi_awready) begin
                    o_axi_awvalid <= 1'b0;
                    wr_aw_done <= 1'b1;
                end
                if (i_axi_wready) begin
                    wr_w_done <= 1'b1;
                end
                if ((wr_aw_done || (o_axi_awvalid && i_axi_awready)) &&
                    (wr_w_done || i_axi_wready)) begin
                    o_dbg_wr_done <= 1'b1;
                    state <= S_IDLE;
                end
            end
            S_RD_WAIT_DATA: begin
                if (o_axi_arvalid && i_axi_arready) begin
                    o_axi_arvalid <= 1'b0;
                end
                if (i_axi_rvalid) begin
                    o_rd_data <= i_axi_rdata;
                    o_rd_data_vld <= 1'b1;
                    o_dbg_rd_done <= 1'b1;
                    state <= S_IDLE;
                end
            end
            default: begin
                state <= S_IDLE;
            end
        endcase
    end
end

endmodule

