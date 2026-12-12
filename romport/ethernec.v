//
// EtherNEC/NetUSBee ROM port NIC implementation
// Copyright (c) 2026 Eugene Azarov <rusjaz@gmail.com>
//
// SPDX-License-Identifier: GPL-2.0-or-later
//

module ethernec
(
    input             clk,
    input             rst,
    input             sel,

    input             rom3_n,
    input             rom4_n,
    input      [15:1] addr,
    output reg [15:0] dout,

    output [31:0] eth_status,
    input         eth_mac_wr,
    input         eth_mac_strobe,
    input   [7:0] eth_mac_byte,
    input         eth_tx_rd,
    input         eth_tx_strobe,
    output  [7:0] eth_tx_byte,
    input         eth_rx_wr,
    input         eth_rx_strobe,
    input   [7:0] eth_rx_byte
);

reg rom4_nd;

always @(posedge clk) begin
    if (rst) rom4_nd <= 1'b1;
    else     rom4_nd <= rom4_n;
end

// netusbee usb chip select
wire usb_cs = addr[15];

reg  [7:0] ls574; // d[7:0] for usb chip
wire ls574_we = sel && (rom4_n && ~rom4_nd);

always @(posedge clk) begin
    if (ls574_we) begin
        ls574 <= addr[8:1];
    end
end

wire [7:0] eth_dout;
wire [7:0] eth_unused;

wire rd = sel && ~rom4_n && ~usb_cs;
wire wr = sel && ~rom3_n && ~usb_cs;

always @(*) begin
    dout = 16'hffff;
    if (rd) begin
        dout = { eth_dout, 8'hff };
    end else if (sel && ~rom3_n) begin
        // for 74LS245 and 74LS574 loopback test
        dout = { addr[8:1], ls574 };
    end
end

rtl8019 rtl8019_eth
(
    .clk ( clk ),
    .rst ( rst ),

    .rd   ( rd ),
    .wr   ( wr ),
    .addr ( addr[13:9] ),
    .din  ( { 8'h00, addr[8:1] } ),
    .dout ( { eth_unused, eth_dout } ),
    .irq  ( ),

    .status     ( eth_status     ),
    .mac_wr     ( eth_mac_wr     ),
    .mac_strobe ( eth_mac_strobe ),
    .mac_byte   ( eth_mac_byte   ),
    .tx_rd      ( eth_tx_rd      ),
    .tx_strobe  ( eth_tx_strobe  ),
    .tx_byte    ( eth_tx_byte    ),
    .rx_wr      ( eth_rx_wr      ),
    .rx_strobe  ( eth_rx_strobe  ),
    .rx_byte    ( eth_rx_byte    )
);

endmodule
