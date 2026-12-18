-- SPDX-License-Identifier: GPL-2.0-or-later
-- Postdissector for the Grey/TTGO classic pairing lab captures.
--
-- Interface 0: HackRF BR/EDR records annotated by classic-link.py. Some
--   carry a CRC-verified plaintext payload from metadata.c. Wireshark
--   decodes those payloads itself (btlmp, btl2cap); this script adds names.
-- Interface 1: inbound HCI events from the Grey UART log. With
--   classic-link.py --align-hci, events that the radio traffic proves were
--   earlier are moved; the UART log time is kept in the comment.
--
-- Added per frame: log addresses, inferred direction, LMP name and
-- transaction initiator, pairing phase, and a link to the nearest frame of
-- the same phase on the other layer. Run with two passes (-2 in tshark) to
-- get links that point forward.
local lab = Proto("classiclab", "Classic lab link (inferred from logs and POLL timing)")

local f = {
    central    = ProtoField.ether("classiclab.central", "Central (log)"),
    peripheral = ProtoField.ether("classiclab.peripheral", "Peripheral (log)"),
    src        = ProtoField.ether("classiclab.src", "Source (inferred)"),
    dst        = ProtoField.ether("classiclab.dst", "Destination (inferred)"),
    dir        = ProtoField.string("classiclab.dir", "Direction (inferred)"),
    residual   = ProtoField.int32("classiclab.residual_us", "Slot residual (us)"),
    layer      = ProtoField.string("classiclab.layer", "Layer"),
    lmp        = ProtoField.string("classiclab.lmp", "LMP PDU"),
    initiator  = ProtoField.string("classiclab.initiator", "Transaction initiated by"),
    phase      = ProtoField.string("classiclab.phase", "Pairing phase"),
    peer       = ProtoField.framenum("classiclab.other_layer", "Same phase, other layer"),
    peer_dt    = ProtoField.int32("classiclab.other_layer_dt_ms", "Time to other layer (ms, HCI time approximate)"),
    uart       = ProtoField.double("classiclab.uart_delay_ms", "UART log time later by (ms)"),
    aligned    = ProtoField.string("classiclab.aligned", "Time aligned"),
    payload    = ProtoField.bool("classiclab.payload_verified", "CRC-verified payload from IQ"),
}
lab.fields = f

local comment    = Field.new("frame.comment")
local interface  = Field.new("frame.interface_id")
local rf_header  = Field.new("btbredr_rf.packet_header")
local lmp_op     = Field.new("btlmp.opcode.opcode")
local lmp_ext    = Field.new("btlmp.opcode.escaped")
local lmp_tid    = Field.new("btlmp.opcode.tid")
local lmp_acc    = Field.new("btlmp.accept_opcode")
local lmp_acc4   = Field.new("btlmp.accept_opcode4")
local l2cap_cmd  = Field.new("btl2cap.cmd_code")
local hci_evt    = Field.new("bthci_evt.code")

local LMP = {
    [1]="name_req", [2]="name_res", [3]="accepted", [4]="not_accepted",
    [5]="clkoffset_req", [6]="clkoffset_res", [7]="detach", [8]="in_rand",
    [9]="comb_key", [10]="unit_key", [11]="au_rand", [12]="sres",
    [13]="temp_rand", [14]="temp_key", [15]="encryption_mode_req",
    [16]="encryption_key_size_req", [17]="start_encryption_req",
    [18]="stop_encryption_req", [19]="switch_req", [20]="hold",
    [21]="hold_req", [23]="sniff_req", [24]="unsniff_req",
    [31]="incr_power_req", [32]="decr_power_req", [33]="max_power",
    [34]="min_power", [35]="auto_rate", [36]="preferred_rate",
    [37]="version_req", [38]="version_res", [39]="features_req",
    [40]="features_res", [41]="quality_of_service",
    [42]="quality_of_service_req", [43]="SCO_link_req",
    [44]="remove_SCO_link_req", [45]="max_slot", [46]="max_slot_req",
    [47]="timing_accuracy_req", [48]="timing_accuracy_res",
    [49]="setup_complete", [50]="use_semi_permanent_key",
    [51]="host_connection_req", [52]="slot_offset", [53]="page_mode_req",
    [54]="page_scan_mode_req", [55]="supervision_timeout",
    [58]="encryption_key_size_mask_req", [59]="encryption_key_size_mask_res",
    [60]="set_AFH", [61]="encapsulated_header", [62]="encapsulated_payload",
    [63]="simple_pairing_confirm", [64]="simple_pairing_number",
    [65]="DHkey_check", [66]="pause_encryption_aes_req",
}
local LMP_EXT = {
    [1]="accepted_ext", [2]="not_accepted_ext", [3]="features_req_ext",
    [4]="features_res_ext", [5]="clk_adj", [6]="clk_adj_ack", [7]="clk_adj_req",
    [11]="packet_type_table_req", [12]="eSCO_link_req",
    [13]="remove_eSCO_link_req", [16]="channel_classification_req",
    [17]="channel_classification", [21]="sniff_subrating_req",
    [22]="sniff_subrating_res", [23]="pause_encryption_req",
    [24]="resume_encryption_req", [25]="IO_Capability_req",
    [26]="IO_Capability_res", [27]="numeric_comparison_failed",
    [28]="passkey_failed", [29]="oob_failed", [30]="keypress_notification",
    [31]="power_control_req", [32]="power_control_res", [33]="ping_req",
    [34]="ping_res",
}

local SETUP   = "Link setup"
local IOCAP   = "SSP 1: IO capabilities"
local PUBKEY  = "SSP 1: public key exchange"
local AUTH1   = "SSP 2: authentication stage 1"
local DHKEY   = "SSP 3: DHKey check"
local LKAUTH  = "Link key authentication"
local ENC     = "Encryption"
local L2SIG   = "L2CAP signalling"

local LMP_PHASE = {
    [1]=SETUP, [2]=SETUP, [5]=SETUP, [6]=SETUP, [35]=SETUP, [37]=SETUP,
    [38]=SETUP, [39]=SETUP, [40]=SETUP, [45]=SETUP, [46]=SETUP, [47]=SETUP,
    [48]=SETUP, [49]=SETUP, [51]=SETUP, [52]=SETUP, [55]=SETUP, [60]=SETUP,
    [61]=PUBKEY, [62]=PUBKEY, [63]=AUTH1, [64]=AUTH1, [65]=DHKEY,
    [8]=LKAUTH, [9]=LKAUTH, [11]=LKAUTH, [12]=LKAUTH,
    [15]=ENC, [16]=ENC, [17]=ENC, [18]=ENC, [66]=ENC,
}
local LMP_EXT_PHASE = {
    [3]=SETUP, [4]=SETUP, [11]=SETUP, [16]=SETUP, [17]=SETUP,
    [23]=ENC, [24]=ENC, [25]=IOCAP, [26]=IOCAP, [27]=AUTH1,
    [28]=AUTH1, [29]=AUTH1, [30]=AUTH1,
}
local HCI_PHASE = {
    [0x03]=SETUP, [0x04]=SETUP, [0x07]=SETUP, [0x0b]=SETUP,
    [0x31]=IOCAP, [0x32]=IOCAP, [0x33]=AUTH1, [0x34]=AUTH1, [0x3b]=AUTH1,
    [0x36]=DHKEY, [0x06]=LKAUTH, [0x16]=LKAUTH, [0x17]=LKAUTH,
    [0x08]=ENC, [0x30]=ENC,
}

-- frame number -> {layer, phase, time}; filled on the first pass.
local seen = {}

local function value(field)
    local v = field()
    return v and v.value
end

local function describe_lmp()
    local op = value(lmp_op)
    if not op then return end
    local name, phase
    if op == 127 then
        local ext = value(lmp_ext)
        name = LMP_EXT[ext] or ("ext_" .. tostring(ext))
        phase = LMP_EXT_PHASE[ext]
        if ext == 1 or ext == 2 then
            local a = value(lmp_acc4)
            if a then
                name = name .. "(" .. (LMP_EXT[a] or tostring(a)) .. ")"
                phase = LMP_EXT_PHASE[a]
            end
        end
    else
        name = LMP[op] or ("op_" .. op)
        phase = LMP_PHASE[op]
        if op == 3 or op == 4 then
            local a = value(lmp_acc)
            if a then
                name = name .. "(" .. (LMP[a] or tostring(a)) .. ")"
                phase = LMP_PHASE[a]
            end
        end
    end
    return "LMP_" .. name, phase
end

local function nearest(n, entry)
    local best, best_dt
    for m, other in pairs(seen) do
        if other.layer ~= entry.layer and other.phase == entry.phase then
            local dt = math.abs(other.time - entry.time)
            if not best_dt or dt < best_dt or (dt == best_dt and m < best) then
                best, best_dt = m, dt
            end
        end
    end
    return best
end

function lab.dissector(tvb, pinfo, tree)
    local iface = value(interface)
    local phase, lmp, layer
    local node

    pinfo.cols.info:clear_fence()
    if iface == 1 then
        local code = value(hci_evt)
        if not code then return end
        layer, phase = "HCI (Grey UART log)", HCI_PHASE[code]
        node = tree:add(lab, tvb(0, 0))
        node:add(f.layer, layer):set_generated()
        local note = comment()
        local late, why = tostring(note or ""):match(
            "UART log time ([%+%-][%d%.]+) ms later; aligned ([^.]+)%.")
        if late then
            node:add(f.uart, tonumber(late)):set_generated()
            node:add(f.aligned, why):set_generated()
            pinfo.cols.info:append(string.format(" [UART log %+.1f ms]", tonumber(late)))
        end
    else
        local note = comment()
        if not note or not rf_header() then return end
        local c, p, dir, dt = tostring(note):match(
            "^ClassicLab ([%x:]+) ([%x:]+) (%w+) residual_us=(%-?%d+)")
        if not c or #c ~= 17 or #p ~= 17 then return end
        layer = "RF (HackRF)"
        local a, b = Address.ether(c), Address.ether(p)
        node = tree:add(lab, tvb(0, 0))
        node:add(f.layer, layer):set_generated()
        node:add(f.central, a):set_generated()
        node:add(f.peripheral, b):set_generated()
        node:add(f.residual, tonumber(dt)):set_generated()
        node:add(f.dir, dir):set_generated()
        if tostring(note):find("CRC-verified payload", 1, true) then
            node:add(f.payload, true):set_generated()
        end
        if dir == "C2P" or dir == "P2C" then
            if dir == "P2C" then a, b = b, a end
            node:add(f.src, a):set_generated()
            node:add(f.dst, b):set_generated()
            pinfo.src, pinfo.dst = a, b
        end

        lmp, phase = describe_lmp()
        if lmp then
            node:add(f.lmp, lmp):set_generated()
            local tid = value(lmp_tid)
            if tid then
                node:add(f.initiator, tid == 0 and "Central (TTGO)" or "Peripheral (Grey)")
                    :set_generated()
            end
            pinfo.cols.info:set(lmp .. (tid == 0 and " [TID C]" or " [TID P]"))
        elseif value(l2cap_cmd) then
            phase = L2SIG
        end
        pinfo.cols.info:append(" [inferred " .. dir .. "]")
    end

    if not phase then return end
    node:add(f.phase, phase):set_generated()
    pinfo.cols.info:append(" {" .. phase .. "}")

    local n = pinfo.number
    if not pinfo.visited then
        seen[n] = {layer = layer, phase = phase, time = pinfo.abs_ts}
    end
    local entry = seen[n]
    if not entry then return end
    local m = nearest(n, entry)
    if m then
        node:add(f.peer, m):set_generated()
        node:add(f.peer_dt, math.floor((seen[m].time - entry.time) * 1000 + 0.5))
            :set_generated()
    end
end

function lab.init()
    seen = {}
end

register_postdissector(lab)
