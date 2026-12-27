#!/usr/bin/env python3
"""Exercise Ed25519 image signing and reject a one-byte-tampered image."""

import pathlib
import subprocess
import tempfile


def run(*args: str, expected_success: bool = True) -> subprocess.CompletedProcess[str]:
    result = subprocess.run(args, capture_output=True, text=True, check=False)
    if (result.returncode == 0) != expected_success:
        raise RuntimeError(
            f"unexpected command result for {' '.join(args[:2])}: "
            f"{result.stderr.strip() or result.stdout.strip()}"
        )
    return result


def main() -> int:
    with tempfile.TemporaryDirectory(prefix="portfolio-secure-boot-") as temp:
        root = pathlib.Path(temp)
        private_key = root / "signing-key.pem"
        public_key = root / "verification-key.pem"
        image = root / "firmware.bin"
        signature = root / "firmware.sig"
        tampered = root / "firmware-tampered.bin"

        image.write_bytes(b"portfolio-firmware-image-v1\x00\x01\x02")
        version = 1
        signed_message = root / "signed-message.bin"
        signed_message.write_bytes(
            version.to_bytes(4, "little")
            + len(image.read_bytes()).to_bytes(4, "little")
            + image.read_bytes()
        )
        run("openssl", "genpkey", "-algorithm", "Ed25519", "-out", str(private_key))
        run(
            "openssl", "pkey", "-in", str(private_key), "-pubout",
            "-out", str(public_key)
        )
        run(
            "openssl", "pkeyutl", "-sign", "-rawin", "-inkey", str(private_key),
            "-in", str(signed_message), "-out", str(signature)
        )
        run(
            "openssl", "pkeyutl", "-verify", "-rawin", "-pubin",
            "-inkey", str(public_key), "-in", str(signed_message),
            "-sigfile", str(signature)
        )
        tampered.write_bytes(image.read_bytes()[:-1] + b"\x03")
        tampered_message = root / "tampered-message.bin"
        tampered_message.write_bytes(
            version.to_bytes(4, "little")
            + len(tampered.read_bytes()).to_bytes(4, "little")
            + tampered.read_bytes()
        )
        run(
            "openssl", "pkeyutl", "-verify", "-rawin", "-pubin",
            "-inkey", str(public_key), "-in", str(tampered_message),
            "-sigfile", str(signature), expected_success=False
        )
        version_tampered_message = root / "version-tampered-message.bin"
        version_tampered_message.write_bytes(
            (version + 1).to_bytes(4, "little")
            + len(image.read_bytes()).to_bytes(4, "little")
            + image.read_bytes()
        )
        run(
            "openssl", "pkeyutl", "-verify", "-rawin", "-pubin",
            "-inkey", str(public_key), "-in", str(version_tampered_message),
            "-sigfile", str(signature), expected_success=False
        )
        print("Ed25519 signature accepted for original image.")
        print("Ed25519 signature rejected after one-byte image modification.")
        print("Ed25519 signature rejected after version metadata modification.")
        print("Temporary keys were deleted with the test directory.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
