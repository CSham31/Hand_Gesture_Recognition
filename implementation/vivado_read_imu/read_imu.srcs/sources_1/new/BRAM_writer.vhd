-- BRAM layout (32-bit words):
--   word 0  : magic 0x494D5532      word 1 : SAMPLE_COUNT (written LAST for every sample)
--   word 16 + 8*(seq mod 256) + k   : slot k
--     k=0 seq | k=1 timestamp (ticks of clk) | k=2 {ay,ax} | k=3 {gx,az} | k=4 {gz,gy}
--     k=5 {0x0000, WHO_AM_I, STATUS} | k=6,7 reserved
----------------------------------------------------------------------------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity BRAM_Writer is
  port (
    clk        : in  std_logic;                       -- SAME clock as CTRL and Address_handler
    rst        : in  std_logic;                       -- SAME reset as CTRL and Address_handler
    -- from CTRL
    data1      : in  std_logic_vector(7 downto 0);
    data_ready : in  std_logic;                       -- one-clock pulse per finished register read
    -- to Address_handler: advance to the next ROM entry (replaces next_reg_sw)
    next_reg   : out std_logic;
    -- BRAM port B (check the real widths in the generated IP!)
    clkb       : out std_logic;                       -- copy of clk, so the BRAM port B runs on the writer clock
    rstb       : out std_logic;                       -- tied to '0'
    addrb      : out std_logic_vector(31 downto 0);   -- BYTE address when the IP is in BRAM-controller mode
    dinb       : out std_logic_vector(31 downto 0);
    doutb      : in  std_logic_vector(31 downto 0);   -- unused, but part of the BRAM interface
    web        : out std_logic_vector(3 downto 0);
    enb        : out std_logic
  );
end entity BRAM_Writer;

architecture rtl of BRAM_Writer is
  type state_t is (S_INIT, S_READ, S_CHECK, S_WRITE);
  signal state : state_t := S_INIT;

  type raw_t is array (0 to 15) of std_logic_vector(7 downto 0);
  signal raw : raw_t := (others => (others => '0'));

  signal idx      : unsigned(3 downto 0)  := (others => '0');  -- ROM entry being read
  signal wr_idx   : unsigned(3 downto 0)  := (others => '0');  -- word being written
  signal seq      : unsigned(31 downto 0) := (others => '0');
  signal ticks    : unsigned(31 downto 0) := (others => '0');  -- free-running timestamp counter
  signal ts_frame : unsigned(31 downto 0) := (others => '0');

  signal waddr : unsigned(11 downto 0) := (others => '0');     -- WORD index (4096 words = 16 KB)
  signal wdata : std_logic_vector(31 downto 0) := (others => '0');
  signal we_r  : std_logic := '0';
  signal nr_r  : std_logic := '0';
  signal skip : std_logic := '0';

  constant MAGIC     : std_logic_vector(31 downto 0) := x"494D5532";
  constant SLOT_BASE : natural := 16;                          -- word index of slot 0

  -- Group the discrete port B pins into ONE BRAM interface for the block design
  
  attribute X_INTERFACE_INFO : string;
  attribute X_INTERFACE_INFO of clkb  : signal is "xilinx.com:interface:bram:1.0 BRAM_PORTB CLK";
  attribute X_INTERFACE_INFO of rstb  : signal is "xilinx.com:interface:bram:1.0 BRAM_PORTB RST";
  attribute X_INTERFACE_INFO of addrb : signal is "xilinx.com:interface:bram:1.0 BRAM_PORTB ADDR";
  attribute X_INTERFACE_INFO of dinb  : signal is "xilinx.com:interface:bram:1.0 BRAM_PORTB DIN";
  attribute X_INTERFACE_INFO of doutb : signal is "xilinx.com:interface:bram:1.0 BRAM_PORTB DOUT";
  attribute X_INTERFACE_INFO of web   : signal is "xilinx.com:interface:bram:1.0 BRAM_PORTB WE";
  attribute X_INTERFACE_INFO of enb   : signal is "xilinx.com:interface:bram:1.0 BRAM_PORTB EN";
  attribute X_INTERFACE_PARAMETER : string;
  attribute X_INTERFACE_PARAMETER of clkb : signal is "XIL_INTERFACENAME BRAM_PORTB, MASTER_TYPE BRAM_CTRL";
begin
  clkb     <= clk;
  rstb     <= '0';
  next_reg <= nr_r;
  addrb    <= std_logic_vector(resize(waddr & "00", 32));      -- word index -> byte address
  dinb     <= wdata;
  web      <= (others => we_r);
  enb      <= '1';

  process (clk, rst)
    variable slot : unsigned(11 downto 0);
  begin
    if rst = '1' then
      state  <= S_INIT;
      idx    <= (others => '0');
      wr_idx <= (others => '0');
      seq    <= (others => '0');
      ticks  <= (others => '0');
      we_r   <= '0';
      nr_r   <= '0';
      skip <= '0';
    elsif rising_edge(clk) then
      ticks <= ticks + 1;
      we_r  <= '0';                                            -- defaults: one-cycle pulses
      nr_r  <= '0';

      case state is

        -- write the header once: magic, then count = 0 ---------------------------------
        when S_INIT =>
          we_r <= '1';
          if wr_idx = 0 then
            waddr  <= to_unsigned(0, 12);
            wdata  <= MAGIC;
            wr_idx <= wr_idx + 1;
          else
            waddr  <= to_unsigned(1, 12);
            wdata  <= (others => '0');
            wr_idx <= (others => '0');
            state  <= S_READ;
          end if;

        -- collect 16 bytes, one per data_ready pulse ----------------------------------
--        when S_READ =>
--          if data_ready = '1' then
--            raw(to_integer(idx)) <= data1;
--            if idx = 0 then
--              ts_frame <= ticks;                               -- timestamp = start of the frame
--            end if;
--            nr_r <= '1';                                       -- ask Address_handler for the next entry
--            if idx = 15 then
--              idx   <= (others => '0');                        -- counter wraps to 0 by itself
--              state <= S_CHECK;
--            else
--              idx <= idx + 1;
--            end if;
--          end if;
          when S_READ =>
              if data_ready = '1' then
                if skip = '1' then
                  skip <= '0';                       -- ignore the read that still used the old address
                elsif idx = 0 and data1(1 downto 0) /= "11" then
                  null;                              -- STATUS: not both new yet, stay on index 0
                else
                  raw(to_integer(idx)) <= data1;
                  if idx = 0 then
                    ts_frame <= ticks;
                  end if;
                  nr_r <= '1';
                  skip <= '1';                       -- the next read will still be stale
                  if idx = 15 then
                    idx   <= (others => '0');
                    state <= S_CHECK;
                  else
                    idx <= idx + 1;
                  end if;
                end if;
              end if;

        -- keep the frame only if BOTH new-data bits are set (bit0 XLDA, bit1 GDA) ----
        when S_CHECK =>
          wr_idx <= (others => '0');
          if raw(0)(1 downto 0) = "11" then
            state <= S_WRITE;
          else
            state <= S_READ;
          end if;

        -- 8 slot words, then the count LAST ---------------------------------------------
        when S_WRITE =>
          slot := to_unsigned(SLOT_BASE, 12) + resize(seq(7 downto 0) & "000", 12);
          we_r <= '1';
          case to_integer(wr_idx) is
            when 0 => waddr <= slot;     wdata <= std_logic_vector(seq);
            when 1 => waddr <= slot + 1; wdata <= std_logic_vector(ts_frame);
            when 2 => waddr <= slot + 2; wdata <= raw(10) & raw(9) & raw(8) & raw(7);    -- {ay, ax}
            when 3 => waddr <= slot + 3; wdata <= raw(2)  & raw(1) & raw(12) & raw(11);  -- {gx, az}
            when 4 => waddr <= slot + 4; wdata <= raw(6)  & raw(5) & raw(4)  & raw(3);   -- {gz, gy}
            when 5 => waddr <= slot + 5; wdata <= x"0000" & raw(13) & raw(0);            -- WHO_AM_I | STATUS
            when 6 => waddr <= slot + 6; wdata <= (others => '0');
            when 7 => waddr <= slot + 7; wdata <= (others => '0');
            when others =>                                       -- 8: publish the sample
              waddr <= to_unsigned(1, 12);
              wdata <= std_logic_vector(seq + 1);
              seq   <= seq + 1;
              state <= S_READ;
          end case;
          if wr_idx = 8 then
            wr_idx <= (others => '0');
          else
            wr_idx <= wr_idx + 1;
          end if;

      end case;
    end if;
  end process;
end architecture rtl;
