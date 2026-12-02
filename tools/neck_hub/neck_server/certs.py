"""Self-signed certificate for the HTTPS listener.

WebXR needs a secure page, so the Quest loads https://<pc-ip>:8443 and
accepts this certificate's warning once. It is created on first start and
then kept: the robot can pin its SHA-256 fingerprint (pc.cert_sha256 in the
robot's config), and a new certificate would break that pin.
"""

import datetime
import hashlib
import ipaddress

from cryptography import x509
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import rsa
from cryptography.x509.oid import NameOID

from .config import CERT_DIR

CERT = CERT_DIR / "cert.pem"
KEY = CERT_DIR / "key.pem"


def ensure_cert(pc_ip):
    """Create the certificate if missing. Returns (cert_path, key_path, sha256_hex)."""
    if not (CERT.exists() and KEY.exists()):
        CERT_DIR.mkdir(parents=True, exist_ok=True)
        key = rsa.generate_private_key(public_exponent=65537, key_size=2048)
        name = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, "neck")])
        sans = [x509.DNSName("localhost"), x509.IPAddress(ipaddress.ip_address("127.0.0.1"))]
        if pc_ip:
            sans.append(x509.IPAddress(ipaddress.ip_address(pc_ip)))
        now = datetime.datetime.now(datetime.timezone.utc)
        cert = (x509.CertificateBuilder()
                .subject_name(name).issuer_name(name)
                .public_key(key.public_key())
                .serial_number(x509.random_serial_number())
                .not_valid_before(now - datetime.timedelta(days=1))
                .not_valid_after(now + datetime.timedelta(days=3650))
                .add_extension(x509.SubjectAlternativeName(sans), critical=False)
                .sign(key, hashes.SHA256()))
        KEY.write_bytes(key.private_bytes(serialization.Encoding.PEM,
                                          serialization.PrivateFormat.TraditionalOpenSSL,
                                          serialization.NoEncryption()))
        KEY.chmod(0o600)
        CERT.write_bytes(cert.public_bytes(serialization.Encoding.PEM))
    cert = x509.load_pem_x509_certificate(CERT.read_bytes())
    der = cert.public_bytes(serialization.Encoding.DER)
    return CERT, KEY, hashlib.sha256(der).hexdigest()
