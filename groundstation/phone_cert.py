# -*- coding: utf-8 -*-
"""给 phone_control 生成自签名 HTTPS 证书（iOS 的陀螺仪接口必须 HTTPS）。"""
import datetime
import ipaddress
import os
import socket

from cryptography import x509
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import rsa
from cryptography.x509.oid import NameOID
from cryptography.x509 import IPAddress, DNSName


def local_ips():
    ips = []
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ip = info[4][0]
            if not ip.startswith("127.") and ip not in ips:
                ips.append(ip)
    except Exception:
        pass
    return ips or ["127.0.0.1"]


def ensure_cert(cert_path, key_path, force=False):
    if force:
        for f in (cert_path, key_path):
            if os.path.exists(f):
                os.remove(f)
    if os.path.exists(cert_path) and os.path.exists(key_path):
        return False

    key = rsa.generate_private_key(public_exponent=65537, key_size=2048)
    name = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, "AEAI car control")])
    now = datetime.datetime.utcnow()

    san = [IPAddress(ipaddress.ip_address(ip)) for ip in local_ips()]
    san.append(DNSName("localhost"))

    cert = (
        x509.CertificateBuilder()
        .subject_name(name)
        .issuer_name(name)
        .public_key(key.public_key())
        .serial_number(x509.random_serial_number())
        .not_valid_before(now - datetime.timedelta(days=1))
        .not_valid_after(now + datetime.timedelta(days=365))
        .add_extension(x509.SubjectAlternativeName(san), critical=False)
        .sign(key, hashes.SHA256())
    )

    with open(key_path, "wb") as f:
        f.write(key.private_bytes(
            encoding=serialization.Encoding.PEM,
            format=serialization.PrivateFormat.TraditionalOpenSSL,
            encryption_algorithm=serialization.NoEncryption()))
    with open(cert_path, "wb") as f:
        f.write(cert.public_bytes(serialization.Encoding.PEM))

    return True


if __name__ == "__main__":
    d = r"D:\AIGI_CAR\groundstation"
    print("cert created:", ensure_cert(os.path.join(d, "cert.pem"), os.path.join(d, "key.pem")))
    print("IPs:", local_ips())

