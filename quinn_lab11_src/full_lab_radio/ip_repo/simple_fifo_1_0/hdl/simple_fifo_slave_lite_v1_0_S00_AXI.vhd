--------------------------------------------------------------------------------
-- File:        simple_fifo_slave_lite_v1_0_S00_AXI.vhd
-- Author:      Colin Quinn
-- Course:      EN.525.742 - System-on-a-Chip FPGA Design Laboratory
-- Target:      Digilent Zybo Z7-20
-- Assignment:  Lab 11 - Milestone 2: Custom AXI-Stream to AXI-Lite FIFO
--
-- Register Map:
--   0x00 (RO) : FIFO_DATA_REG   - Pop next 32-bit sample word
--   0x04 (RO) : FIFO_COUNT_REG  - Current unread word count (0..4096)
--   0x08 (RW) : FIFO_CTRL_REG   - Bit 0: software FIFO flush/reset (1 = clear)
--   0x0C (RO) : FIFO_STATUS_REG - Bit 0: empty, Bit 1: full
--------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
-- [EDIT 1 of 5] Include Xilinx Parameterized Macros library for xpm_fifo_sync
library xpm;
use xpm.vcomponents.all;

entity simple_fifo_slave_lite_v1_0_S00_AXI is
	generic (
		-- Users to add parameters here

		-- User parameters ends
		-- Do not modify the parameters beyond this line

		-- Width of S_AXI data bus
		C_S_AXI_DATA_WIDTH	: integer	:= 32;
		-- Width of S_AXI address bus
		C_S_AXI_ADDR_WIDTH	: integer	:= 4
	);
	port (
		-- [EDIT 2 of 5] Users to add ports here: AXI4-Stream Slave input
		s_axis_tdata	: in  std_logic_vector(31 downto 0);
		s_axis_tvalid	: in  std_logic;
		s_axis_tready	: out std_logic;
		-- User ports ends
		-- Do not modify the ports beyond this line

		-- Global Clock Signal
		S_AXI_ACLK	: in std_logic;
		-- Global Reset Signal. This Signal is Active LOW
		S_AXI_ARESETN	: in std_logic;
		-- Write address (issued by master, acceped by Slave)
		S_AXI_AWADDR	: in std_logic_vector(C_S_AXI_ADDR_WIDTH-1 downto 0);
		-- Write channel Protection type.
		S_AXI_AWPROT	: in std_logic_vector(2 downto 0);
		-- Write address valid.
		S_AXI_AWVALID	: in std_logic;
		-- Write address ready.
		S_AXI_AWREADY	: out std_logic;
		-- Write data (issued by master, acceped by Slave)
		S_AXI_WDATA	: in std_logic_vector(C_S_AXI_DATA_WIDTH-1 downto 0);
		-- Write strobes.
		S_AXI_WSTRB	: in std_logic_vector((C_S_AXI_DATA_WIDTH/8)-1 downto 0);
		-- Write valid.
		S_AXI_WVALID	: in std_logic;
		-- Write ready.
		S_AXI_WREADY	: out std_logic;
		-- Write response.
		S_AXI_BRESP	: out std_logic_vector(1 downto 0);
		-- Write response valid.
		S_AXI_BVALID	: out std_logic;
		-- Response ready.
		S_AXI_BREADY	: in std_logic;
		-- Read address (issued by master, acceped by Slave)
		S_AXI_ARADDR	: in std_logic_vector(C_S_AXI_ADDR_WIDTH-1 downto 0);
		-- Protection type.
		S_AXI_ARPROT	: in std_logic_vector(2 downto 0);
		-- Read address valid.
		S_AXI_ARVALID	: in std_logic;
		-- Read address ready.
		S_AXI_ARREADY	: out std_logic;
		-- Read data (issued by slave)
		S_AXI_RDATA	: out std_logic_vector(C_S_AXI_DATA_WIDTH-1 downto 0);
		-- Read response.
		S_AXI_RRESP	: out std_logic_vector(1 downto 0);
		-- Read valid.
		S_AXI_RVALID	: out std_logic;
		-- Read ready.
		S_AXI_RREADY	: in std_logic
	);
end simple_fifo_slave_lite_v1_0_S00_AXI;

architecture arch_imp of simple_fifo_slave_lite_v1_0_S00_AXI is

	-- AXI4LITE signals
	signal axi_awaddr	: std_logic_vector(C_S_AXI_ADDR_WIDTH-1 downto 0);
	signal axi_awready	: std_logic;
	signal axi_wready	: std_logic;
	signal axi_bresp	: std_logic_vector(1 downto 0);
	signal axi_bvalid	: std_logic;
	signal axi_araddr	: std_logic_vector(C_S_AXI_ADDR_WIDTH-1 downto 0);
	signal axi_arready	: std_logic;
	signal axi_rdata	: std_logic_vector(C_S_AXI_DATA_WIDTH-1 downto 0);
	signal axi_rresp	: std_logic_vector(1 downto 0);
	signal axi_rvalid	: std_logic;

	constant ADDR_LSB          : integer := (C_S_AXI_DATA_WIDTH/32) + 1;
	constant OPT_MEM_ADDR_BITS : integer := 1;

	---- Number of Slave Registers 4
	signal slv_reg0	: std_logic_vector(C_S_AXI_DATA_WIDTH-1 downto 0);
	signal slv_reg1	: std_logic_vector(C_S_AXI_DATA_WIDTH-1 downto 0);
	signal slv_reg2	: std_logic_vector(C_S_AXI_DATA_WIDTH-1 downto 0);
	signal slv_reg3	: std_logic_vector(C_S_AXI_DATA_WIDTH-1 downto 0);
	signal byte_index : integer;

	signal mem_logic : std_logic_vector(ADDR_LSB + OPT_MEM_ADDR_BITS downto ADDR_LSB);

	-- State machine local parameters
	constant Idle  : std_logic_vector(1 downto 0) := "00";
	constant Raddr : std_logic_vector(1 downto 0) := "10";
	constant Rdata : std_logic_vector(1 downto 0) := "11";
	constant Waddr : std_logic_vector(1 downto 0) := "10";
	constant Wdata : std_logic_vector(1 downto 0) := "11";

	-- State machine variables
	signal state_read  : std_logic_vector(1 downto 0);
	signal state_write : std_logic_vector(1 downto 0);

	-- [EDIT 3 of 5] Internal FIFO signals (4096-word depth -> 13-bit count)
	signal fifo_rst         : std_logic;
	signal fifo_wr_en       : std_logic;
	signal fifo_rd_en       : std_logic;
	signal fifo_dout        : std_logic_vector(31 downto 0);
	signal fifo_full        : std_logic;
	signal fifo_empty       : std_logic;
	signal fifo_rd_count    : std_logic_vector(12 downto 0);
	signal fifo_wr_rst_busy : std_logic;
	signal fifo_rd_rst_busy : std_logic;

begin
	-- I/O Connections assignments
	S_AXI_AWREADY <= axi_awready;
	S_AXI_WREADY  <= axi_wready;
	S_AXI_BRESP   <= axi_bresp;
	S_AXI_BVALID  <= axi_bvalid;
	S_AXI_ARREADY <= axi_arready;
	S_AXI_RDATA   <= axi_rdata;
	S_AXI_RRESP   <= axi_rresp;
	S_AXI_RVALID  <= axi_rvalid;

	mem_logic <= S_AXI_AWADDR(ADDR_LSB + OPT_MEM_ADDR_BITS downto ADDR_LSB) when (S_AXI_AWVALID = '1')
	             else axi_awaddr(ADDR_LSB + OPT_MEM_ADDR_BITS downto ADDR_LSB);

	-- Implement Write state machine
	process (S_AXI_ACLK)
	begin
	  if rising_edge(S_AXI_ACLK) then
	    if S_AXI_ARESETN = '0' then
	      axi_awready <= '0';
	      axi_wready  <= '0';
	      axi_bvalid  <= '0';
	      axi_bresp   <= (others => '0');
	      state_write <= Idle;
	    else
	      case (state_write) is
	        when Idle =>
	          if (S_AXI_ARESETN = '1') then
	            axi_awready <= '1';
	            axi_wready  <= '1';
	            state_write <= Waddr;
	          else
	            state_write <= state_write;
	          end if;
	        when Waddr =>
	          if (S_AXI_AWVALID = '1' and axi_awready = '1') then
	            axi_awaddr <= S_AXI_AWADDR;
	            if (S_AXI_WVALID = '1') then
	              axi_awready <= '1';
	              state_write <= Waddr;
	              axi_bvalid  <= '1';
	            else
	              axi_awready <= '0';
	              state_write <= Wdata;
	              if (S_AXI_BREADY = '1' and axi_bvalid = '1') then
	                axi_bvalid <= '0';
	              end if;
	            end if;
	          else
	            state_write <= state_write;
	            if (S_AXI_BREADY = '1' and axi_bvalid = '1') then
	              axi_bvalid <= '0';
	            end if;
	          end if;
	        when Wdata =>
	          if (S_AXI_WVALID = '1') then
	            state_write <= Waddr;
	            axi_bvalid  <= '1';
	            axi_awready <= '1';
	          else
	            state_write <= state_write;
	            if (S_AXI_BREADY = '1' and axi_bvalid = '1') then
	              axi_bvalid <= '0';
	            end if;
	          end if;
	        when others =>
	          axi_awready <= '0';
	          axi_wready  <= '0';
	          axi_bvalid  <= '0';
	      end case;
	    end if;
	  end if;
	end process;

	-- Implement memory mapped register select and write logic generation
	process (S_AXI_ACLK)
	begin
	  if rising_edge(S_AXI_ACLK) then
	    if S_AXI_ARESETN = '0' then
	      slv_reg0 <= (others => '0');
	      slv_reg1 <= (others => '0');
	      slv_reg2 <= (others => '0');
	      slv_reg3 <= (others => '0');
	    else
	      if (S_AXI_WVALID = '1') then
	        case (mem_logic) is
	          when b"00" =>
	            for byte_index in 0 to (C_S_AXI_DATA_WIDTH/8-1) loop
	              if (S_AXI_WSTRB(byte_index) = '1') then
	                slv_reg0(byte_index*8+7 downto byte_index*8) <= S_AXI_WDATA(byte_index*8+7 downto byte_index*8);
	              end if;
	            end loop;
	          when b"01" =>
	            for byte_index in 0 to (C_S_AXI_DATA_WIDTH/8-1) loop
	              if (S_AXI_WSTRB(byte_index) = '1') then
	                slv_reg1(byte_index*8+7 downto byte_index*8) <= S_AXI_WDATA(byte_index*8+7 downto byte_index*8);
	              end if;
	            end loop;
	          when b"10" =>
	            for byte_index in 0 to (C_S_AXI_DATA_WIDTH/8-1) loop
	              if (S_AXI_WSTRB(byte_index) = '1') then
	                slv_reg2(byte_index*8+7 downto byte_index*8) <= S_AXI_WDATA(byte_index*8+7 downto byte_index*8);
	              end if;
	            end loop;
	          when b"11" =>
	            for byte_index in 0 to (C_S_AXI_DATA_WIDTH/8-1) loop
	              if (S_AXI_WSTRB(byte_index) = '1') then
	                slv_reg3(byte_index*8+7 downto byte_index*8) <= S_AXI_WDATA(byte_index*8+7 downto byte_index*8);
	              end if;
	            end loop;
	          when others =>
	            slv_reg0 <= slv_reg0;
	            slv_reg1 <= slv_reg1;
	            slv_reg2 <= slv_reg2;
	            slv_reg3 <= slv_reg3;
	        end case;
	      end if;
	    end if;
	  end if;
	end process;

	-- [EDIT 4 of 5] Read state machine: latch axi_rdata on Raddr handshake
	process (S_AXI_ACLK)
	begin
	  if rising_edge(S_AXI_ACLK) then
	    if S_AXI_ARESETN = '0' then
	      axi_arready <= '0';
	      axi_rvalid  <= '0';
	      axi_rresp   <= (others => '0');
	      axi_rdata   <= (others => '0');
	      axi_araddr  <= (others => '0');
	      state_read  <= Idle;
	    else
	      case (state_read) is
	        when Idle =>
	          if (S_AXI_ARESETN = '1') then
	            axi_arready <= '1';
	            state_read  <= Raddr;
	          else
	            state_read <= state_read;
	          end if;
	        when Raddr =>
	          if (S_AXI_ARVALID = '1' and axi_arready = '1') then
	            state_read  <= Rdata;
	            axi_rvalid  <= '1';
	            axi_arready <= '0';
	            axi_araddr  <= S_AXI_ARADDR;
	            case S_AXI_ARADDR(ADDR_LSB + OPT_MEM_ADDR_BITS downto ADDR_LSB) is
	              when b"00" =>
	                axi_rdata <= fifo_dout;                                     -- 0x00: FIFO_DATA_REG
	              when b"01" =>
	                axi_rdata <= (31 downto 13 => '0') & fifo_rd_count;         -- 0x04: FIFO_COUNT_REG
	              when b"10" =>
	                axi_rdata <= slv_reg2;                                      -- 0x08: FIFO_CTRL_REG
	              when b"11" =>
	                axi_rdata <= (31 downto 2 => '0') & fifo_full & fifo_empty; -- 0x0C: FIFO_STATUS_REG
	              when others =>
	                axi_rdata <= (others => '0');
	            end case;
	          else
	            state_read <= state_read;
	          end if;
	        when Rdata =>
	          if (axi_rvalid = '1' and S_AXI_RREADY = '1') then
	            axi_rvalid  <= '0';
	            axi_arready <= '1';
	            state_read  <= Raddr;
	          else
	            state_read <= state_read;
	          end if;
	        when others =>
	          axi_arready <= '0';
	          axi_rvalid  <= '0';
	      end case;
	    end if;
	  end if;
	end process;

	-- [EDIT 5 of 5] Add user logic here: 4096-word FWFT FIFO

	-- Never stall the broadcaster/DAC; drop samples only if FIFO is completely full
	s_axis_tready <= '1';

	-- Active-high FIFO reset from AXI reset OR software flush bit slv_reg2(0)
	fifo_rst <= (not S_AXI_ARESETN) or slv_reg2(0);

	-- Write incoming radio samples when valid and FIFO is ready and not full
	fifo_wr_en <= s_axis_tvalid and (not fifo_full) and (not fifo_wr_rst_busy);

	-- Pop one word on the exact 1-cycle Raddr handshake for register 0x00 ("00")
	-- In FWFT mode, fifo_dout is latched into axi_rdata on this same clock edge
	fifo_rd_en <= '1' when (state_read = Raddr and
	                        S_AXI_ARVALID = '1' and
	                        axi_arready = '1' and
	                        S_AXI_ARADDR(ADDR_LSB + OPT_MEM_ADDR_BITS downto ADDR_LSB) = "00" and
	                        fifo_empty = '0' and
	                        fifo_rd_rst_busy = '0')
	              else '0';

	u_sample_fifo : xpm_fifo_sync
	  generic map (
	    DOUT_RESET_VALUE    => "0",
	    ECC_MODE            => "no_ecc",
	    FIFO_MEMORY_TYPE    => "block",
	    FIFO_READ_LATENCY   => 0,       -- Must be 0 for FWFT mode
	    FIFO_WRITE_DEPTH    => 4096,    -- ~84 ms buffer at 48.8 kHz
	    FULL_RESET_VALUE    => 0,
	    PROG_EMPTY_THRESH   => 10,
	    PROG_FULL_THRESH    => 4080,
	    RD_DATA_COUNT_WIDTH => 13,      -- log2(4096) + 1
	    READ_DATA_WIDTH     => 32,
	    READ_MODE           => "fwft",  -- First-Word Fall-Through
	    SIM_ASSERT_CHK      => 0,
	    USE_ADV_FEATURES    => "0707",  -- Enables rd_data_count
	    WAKEUP_TIME         => 0,
	    WRITE_DATA_WIDTH    => 32,
	    WR_DATA_COUNT_WIDTH => 13
	  )
	  port map (
	    rst           => fifo_rst,
	    wr_clk        => S_AXI_ACLK,
	    wr_en         => fifo_wr_en,
	    din           => s_axis_tdata,
	    rd_en         => fifo_rd_en,
	    dout          => fifo_dout,
	    full          => fifo_full,
	    empty         => fifo_empty,
	    rd_data_count => fifo_rd_count,
	    wr_rst_busy   => fifo_wr_rst_busy,
	    rd_rst_busy   => fifo_rd_rst_busy,
	    sleep         => '0',
	    injectsbiterr => '0',
	    injectdbiterr => '0',
	    prog_full     => open,
	    wr_data_count => open,
	    overflow      => open,
	    almost_full   => open,
	    wr_ack        => open,
	    prog_empty    => open,
	    underflow     => open,
	    almost_empty  => open,
	    data_valid    => open,
	    sbiterr       => open,
	    dbiterr       => open
	  );

	-- User logic ends

end arch_imp;
