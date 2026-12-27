library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity pwm_counter_vhdl is
    generic (
        PERIOD_CYCLES : positive := 50
    );
    port (
        clk              : in  std_logic;
        reset_n          : in  std_logic;
        duty_basis_points: in  unsigned(15 downto 0);
        pwm_out          : out std_logic
    );
end entity;

architecture rtl of pwm_counter_vhdl is
    function counter_width(value : positive) return positive is
        variable width : positive := 1;
        variable remaining : natural := value - 1;
    begin
        while remaining > 1 loop
            remaining := remaining / 2;
            width := width + 1;
        end loop;
        return width;
    end function;

    signal counter : unsigned(counter_width(PERIOD_CYCLES) - 1 downto 0)
        := (others => '0');
    signal high_cycles : natural range 0 to PERIOD_CYCLES := 0;
begin
    process(all)
        variable duty : natural;
    begin
        duty := to_integer(duty_basis_points);
        if duty > 10000 then
            duty := 10000;
        end if;
        high_cycles <= (PERIOD_CYCLES * duty + 5000) / 10000;
    end process;

    pwm_out <= '1' when to_integer(counter) < high_cycles else '0';

    process(clk, reset_n)
    begin
        if reset_n = '0' then
            counter <= (others => '0');
        elsif rising_edge(clk) then
            if counter = to_unsigned(PERIOD_CYCLES - 1, counter'length) then
                counter <= (others => '0');
            else
                counter <= counter + 1;
            end if;
        end if;
    end process;
end architecture;
