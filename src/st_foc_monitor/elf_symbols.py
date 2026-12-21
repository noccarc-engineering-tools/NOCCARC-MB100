"""Parse ELF symbols for the Studio workbench.

Uses pyelftools when installed. Flat STT_OBJECT symbols are listed, and
DWARF debug info expands struct/union members to dotted names such as
hfot_sensor_raw_data.ins_total_flow (those members are not separate ELF
symbols).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Dict, Iterable, List, Optional, Tuple

import targets

TYPE_SIZE = {
    "uint8_t": 1,
    "int8_t": 1,
    "bool": 1,
    "uint16_t": 2,
    "int16_t": 2,
    "uint32_t": 4,
    "int32_t": 4,
    "float": 4,
    "float32_t": 4,
    "double": 8,
    "u8": 1,
    "u16": 2,
    "u32": 4,
    "i8": 1,
    "i16": 2,
    "i32": 4,
    "f32": 4,
}

# Leaf watches stay small; parents may be larger and are expanded via DWARF.
MAX_LEAF_SIZE = 8
MAX_PARENT_SIZE = 8192


@dataclass(frozen=True)
class Symbol:
    name: str
    address: int
    size: int
    type_name: str
    section: str  # "flash" | "ram" | "other"

    @property
    def writable(self) -> bool:
        return self.section == "ram" and 1 <= self.size <= MAX_LEAF_SIZE


def _section_of(addr: int) -> str:
    return targets.section_of(addr)


def _guess_type(size: int) -> str:
    return {1: "uint8_t", 2: "uint16_t", 4: "uint32_t", 8: "double"}.get(size, "uint8_t")


def _decode_uleb128(data: List[int], index: int = 0) -> Tuple[int, int]:
    result = 0
    shift = 0
    while index < len(data):
        byte = data[index]
        index += 1
        result |= (byte & 0x7F) << shift
        if (byte & 0x80) == 0:
            break
        shift += 7
    return result, index


def _decode_name(value: Any) -> str:
    if value is None:
        return ""
    if isinstance(value, bytes):
        return value.decode("utf-8", "replace")
    return str(value)


def _die_attr(die, name: str):
    attr = die.attributes.get(name)
    return None if attr is None else attr.value


def _follow_type(die):
    cur = die
    seen = set()
    while cur is not None and cur.offset not in seen:
        seen.add(cur.offset)
        if cur.tag in (
            "DW_TAG_typedef",
            "DW_TAG_const_type",
            "DW_TAG_volatile_type",
            "DW_TAG_restrict_type",
        ):
            if "DW_AT_type" not in cur.attributes:
                return cur
            cur = cur.get_DIE_from_attribute("DW_AT_type")
            continue
        break
    return cur


def _type_size_bytes(die) -> Optional[int]:
    if die is None:
        return None
    die = _follow_type(die)
    if die is None:
        return None
    byte_size = _die_attr(die, "DW_AT_byte_size")
    if byte_size is not None:
        return int(byte_size)
    if die.tag == "DW_TAG_base_type":
        # Fallback by name.
        name = _decode_name(_die_attr(die, "DW_AT_name")).lower()
        if "bool" in name or name in ("char", "unsigned char", "signed char"):
            return 1
        if "short" in name:
            return 2
        if "long long" in name or "double" in name:
            return 8
        if "float" in name or "int" in name or "long" in name:
            return 4
    if die.tag == "DW_TAG_pointer_type":
        return 4
    if "DW_AT_type" in die.attributes:
        return _type_size_bytes(die.get_DIE_from_attribute("DW_AT_type"))
    return None


def _type_name(die) -> str:
    if die is None:
        return "uint8_t"
    die = _follow_type(die)
    if die is None:
        return "uint8_t"
    if die.tag == "DW_TAG_base_type":
        name = _decode_name(_die_attr(die, "DW_AT_name")).lower()
        if "float" in name and "double" not in name:
            return "float"
        if "double" in name:
            return "double"
        if "bool" in name or "_Bool" in name:
            return "bool"
        size = _type_size_bytes(die) or 4
        unsigned = "unsigned" in name or name.startswith("uint")
        if size == 1:
            return "uint8_t" if unsigned or "char" in name else "int8_t"
        if size == 2:
            return "uint16_t" if unsigned else "int16_t"
        if size == 8:
            return "uint32_t" if unsigned else "int32_t"  # watch still 4/8 via size
        return "uint32_t" if unsigned else "int32_t"
    if die.tag == "DW_TAG_pointer_type":
        return "uint32_t"
    name = _decode_name(_die_attr(die, "DW_AT_name"))
    return name or _guess_type(_type_size_bytes(die) or 4)


def _parse_member_offset(raw) -> Optional[int]:
    if raw is None:
        return 0
    if isinstance(raw, int):
        return int(raw)
    if isinstance(raw, (list, tuple)):
        data = list(raw)
        if not data:
            return 0
        # DW_OP_plus_uconst
        if data[0] == 0x23:
            value, _ = _decode_uleb128(data, 1)
            return value
        # DW_OP_const* rare forms — try uleb after opcode
        if data[0] in (0x10, 0x11, 0x12):
            value, _ = _decode_uleb128(data, 1)
            return value
        return None
    return None


def _parse_variable_address(raw) -> Optional[int]:
    if raw is None:
        return None
    if isinstance(raw, int):
        return int(raw)
    if not isinstance(raw, (list, tuple)) or not raw:
        return None
    data = list(raw)
    # DW_OP_addr: 0x03 + 4-byte LE address (ARM)
    if data[0] == 0x03 and len(data) >= 5:
        return data[1] | (data[2] << 8) | (data[3] << 16) | (data[4] << 24)
    return None


def _expand_members(
    prefix: str,
    base_addr: int,
    type_die,
    depth: int,
    out: List[Symbol],
    seen: set,
) -> None:
    if depth > 6 or type_die is None:
        return
    type_die = _follow_type(type_die)
    if type_die is None:
        return
    if type_die.tag not in ("DW_TAG_structure_type", "DW_TAG_union_type", "DW_TAG_class_type"):
        return
    for child in type_die.iter_children():
        if child.tag != "DW_TAG_member":
            continue
        member_name = _decode_name(_die_attr(child, "DW_AT_name"))
        if not member_name:
            continue
        offset = _parse_member_offset(_die_attr(child, "DW_AT_data_member_location"))
        if offset is None:
            continue
        member_type = None
        if "DW_AT_type" in child.attributes:
            member_type = child.get_DIE_from_attribute("DW_AT_type")
        member_type = _follow_type(member_type)
        full_name = "%s.%s" % (prefix, member_name)
        addr = base_addr + offset
        sect = _section_of(addr)
        if sect == "other":
            continue
        # Nested struct/union: expand further; also keep expanding arrays? skip for now.
        if member_type is not None and member_type.tag in (
            "DW_TAG_structure_type",
            "DW_TAG_union_type",
            "DW_TAG_class_type",
        ):
            _expand_members(full_name, addr, member_type, depth + 1, out, seen)
            continue
        size = _type_size_bytes(member_type) or 0
        if size <= 0 or size > MAX_LEAF_SIZE:
            continue
        key = (full_name, addr)
        if key in seen:
            continue
        seen.add(key)
        out.append(
            Symbol(
                name=full_name,
                address=addr,
                size=size,
                type_name=_type_name(member_type),
                section=sect,
            )
        )


def _load_dwarf_members(elf) -> List[Symbol]:
    if not elf.has_dwarf_info():
        return []
    dwarf = elf.get_dwarf_info()
    out: List[Symbol] = []
    seen = set()
    for cu in dwarf.iter_CUs():
        for die in cu.iter_DIEs():
            if die.tag != "DW_TAG_variable":
                continue
            name = _decode_name(_die_attr(die, "DW_AT_name"))
            if not name or name.startswith("$"):
                continue
            # Skip locals without location / artificial.
            if "DW_AT_location" not in die.attributes:
                continue
            addr = _parse_variable_address(_die_attr(die, "DW_AT_location"))
            if addr is None or addr == 0:
                continue
            if _section_of(addr) == "other":
                continue
            if "DW_AT_type" not in die.attributes:
                continue
            type_die = _follow_type(die.get_DIE_from_attribute("DW_AT_type"))
            if type_die is None:
                continue
            if type_die.tag in ("DW_TAG_structure_type", "DW_TAG_union_type", "DW_TAG_class_type"):
                _expand_members(name, addr, type_die, 0, out, seen)
    return out


def load_elf_symbols(path: str) -> List[Symbol]:
    try:
        from elftools.elf.elffile import ELFFile
        from elftools.elf.sections import SymbolTableSection
    except ImportError as exc:
        raise RuntimeError(
            "pyelftools is not installed. Run: pip install pyelftools"
        ) from exc

    symbols: List[Symbol] = []
    seen = set()
    with open(path, "rb") as handle:
        elf = ELFFile(handle)
        for section in elf.iter_sections():
            if not isinstance(section, SymbolTableSection):
                continue
            for sym in section.iter_symbols():
                name = sym.name or ""
                if not name or name.startswith("$") or name.startswith("."):
                    continue
                if sym["st_info"]["type"] not in ("STT_OBJECT", "STT_COMMON"):
                    continue
                addr = int(sym["st_value"])
                size = int(sym["st_size"])
                if addr == 0:
                    continue
                sect = _section_of(addr)
                if sect == "other":
                    continue
                # Leaf-sized globals stay; large structs are covered by DWARF members.
                if size <= 0 or size > MAX_LEAF_SIZE:
                    continue
                key = (name, addr)
                if key in seen:
                    continue
                seen.add(key)
                symbols.append(
                    Symbol(
                        name=name,
                        address=addr,
                        size=size,
                        type_name=_guess_type(size),
                        section=sect,
                    )
                )
        try:
            for member in _load_dwarf_members(elf):
                key = (member.name, member.address)
                if key in seen:
                    continue
                seen.add(key)
                symbols.append(member)
        except Exception:
            # Still return flat symbols if DWARF is incomplete.
            pass
    symbols.sort(key=lambda s: s.name.lower())
    return symbols


def filter_symbols(symbols: Iterable[Symbol], query: str) -> List[Symbol]:
    q = (query or "").strip().lower()
    if not q:
        return list(symbols)
    out = []
    for sym in symbols:
        if q in sym.name.lower() or q in ("%08x" % sym.address):
            out.append(sym)
    return out


def pack_value(type_name: str, size: int, text: str) -> bytes:
    import struct

    t = (type_name or "").strip()
    value = text.strip()
    if t in ("float", "float32_t", "f32") or (size == 4 and t == "float"):
        return struct.pack("<f", float(value))
    if t in ("double",) or size == 8:
        return struct.pack("<d", float(value))
    if t in ("int8_t", "i8") or (size == 1 and t.startswith("int")):
        return struct.pack("<b", int(value, 0))
    if t in ("uint8_t", "u8", "bool") or size == 1:
        return struct.pack("<B", int(value, 0) & 0xFF)
    if t in ("int16_t", "i16") or (size == 2 and "int" in t and "uint" not in t):
        return struct.pack("<h", int(value, 0))
    if t in ("uint16_t", "u16") or size == 2:
        return struct.pack("<H", int(value, 0) & 0xFFFF)
    if t in ("int32_t", "i32") or (size == 4 and "int" in t and "uint" not in t):
        return struct.pack("<i", int(value, 0))
    return struct.pack("<I", int(value, 0) & 0xFFFFFFFF)


def unpack_value(type_name: str, size: int, data: bytes) -> float:
    import struct

    if len(data) < size:
        raise ValueError("short read")
    t = (type_name or "").strip()
    raw = data[:size]
    if t in ("float", "float32_t", "f32"):
        return float(struct.unpack("<f", raw)[0])
    if t in ("double",) or size == 8:
        return float(struct.unpack("<d", raw)[0])
    if t in ("int8_t", "i8"):
        return float(struct.unpack("<b", raw)[0])
    if t in ("uint8_t", "u8", "bool") or size == 1:
        return float(struct.unpack("<B", raw)[0])
    if t in ("int16_t", "i16"):
        return float(struct.unpack("<h", raw)[0])
    if t in ("uint16_t", "u16") or size == 2:
        return float(struct.unpack("<H", raw)[0])
    if t in ("int32_t", "i32"):
        return float(struct.unpack("<i", raw)[0])
    if t in ("uint32_t", "u32") or size == 4:
        return float(struct.unpack("<I", raw)[0])
    return float(struct.unpack("<I", raw.ljust(4, b"\x00")[:4])[0])


def format_value(type_name: str, size: int, data: bytes) -> str:
    import struct

    t = (type_name or "").strip()
    raw = data[:size]
    try:
        if t in ("float", "float32_t", "f32"):
            return "%.6g" % struct.unpack("<f", raw)[0]
        if t in ("double",) or size == 8:
            return "%.6g" % struct.unpack("<d", raw)[0]
        if t in ("int8_t", "i8"):
            return str(struct.unpack("<b", raw)[0])
        if t in ("uint8_t", "u8", "bool") or size == 1:
            return str(struct.unpack("<B", raw)[0])
        if t in ("int16_t", "i16"):
            return str(struct.unpack("<h", raw)[0])
        if t in ("uint16_t", "u16") or size == 2:
            return str(struct.unpack("<H", raw)[0])
        if t in ("int32_t", "i32"):
            return str(struct.unpack("<i", raw)[0])
        if size == 4:
            return str(struct.unpack("<I", raw)[0])
    except struct.error:
        return "—"
    return raw.hex()


def override_type(sym: Symbol, type_name: str) -> Symbol:
    size = TYPE_SIZE.get(type_name, sym.size)
    return Symbol(
        name=sym.name,
        address=sym.address,
        size=size,
        type_name=type_name,
        section=sym.section,
    )
