"""Strict device allowlist and shared session token enforcement for BLE/USB phone links.

Compliance rule #4: connect ONLY to an explicitly allowlisted device and verify
a short shared session token on HELLO. Arbitrary nearby devices are always ignored.

Android note: Android rotates BLE advertising Random Private Addresses (RPA),
so the primary allowlist keys are:
  1. Custom advertised 128-bit SERVICE_UUID (enforced during BLE discovery),
  2. Explicit allowlisted BLE device name (case-insensitive exact match), and
  3. Shared session token in the initial HELLO frame.
BLE MAC address allowlisting is strictly OPTIONAL.
"""

from __future__ import annotations

import hmac
from dataclasses import dataclass, field
from typing import FrozenSet, Iterable, Optional


def _norm_addr(address: str) -> str:
    return address.strip().upper().replace("-", ":")


def _norm_name(name: str) -> str:
    return (
        name.strip()
        .replace("\u2019", "'")
        .replace("\u2018", "'")
        .lower()
    )


@dataclass(frozen=True)
class DeviceAllowlist:
    """Allowlist matching our own phone by explicit BLE name (+ optional MAC) & session token."""

    allowed_addresses: FrozenSet[str] = field(default_factory=frozenset)
    allowed_names: FrozenSet[str] = field(default_factory=frozenset)
    shared_token: str = ""

    @classmethod
    def from_config(
        cls,
        addresses: Iterable[str] = (),
        names: Iterable[str] = (),
        shared_token: str = "",
    ) -> "DeviceAllowlist":
        addrs = frozenset(_norm_addr(a) for a in addresses if a and a.strip())
        nms = frozenset(_norm_name(n) for n in names if n and n.strip())
        return cls(
            allowed_addresses=addrs,
            allowed_names=nms,
            shared_token=shared_token.strip(),
        )

    def is_configured(self) -> bool:
        """True only if at least one explicit device name (or optional MAC address) is allowlisted."""
        return bool(self.allowed_names or self.allowed_addresses)

    def matches_ble_device(self, *, address: Optional[str] = None, name: Optional[str] = None) -> bool:
        """Fail-closed BLE discovery check: matches allowlisted name (and optional MAC if configured)."""
        if not self.is_configured():
            return False
        addr_norm = _norm_addr(address) if address else ""
        name_norm = _norm_name(name) if name else ""
        if self.allowed_addresses and self.allowed_names:
            return (addr_norm in self.allowed_addresses) and (name_norm in self.allowed_names)
        if self.allowed_names:
            return name_norm in self.allowed_names
        return addr_norm in self.allowed_addresses

    def verify_hello(
        self,
        *,
        device_name: str,
        token: str,
        address: Optional[str] = None,
        require_device_match: bool = True,
    ) -> tuple[bool, str]:
        """Verify incoming HELLO frame against allowlist and shared session token."""
        if require_device_match and not self.matches_ble_device(address=address, name=device_name):
            return False, f"Device '{device_name}' ({address or 'no-addr'}) is not on allowlist"
        if self.shared_token:
            if not token or not hmac.compare_digest(token.strip(), self.shared_token):
                return False, "Session token mismatch"
        return True, "Allowlisted device and token verified"
