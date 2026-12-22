//! TLS for both directions with Protect: our client identity (the
//! certificate Protect pins) and the ring provider.

use anyhow::{Context, Result};

/// The ring crypto provider. ring has no post-quantum suites (rustls now
/// deprecates this accessor to steer toward aws-lc-rs), but ring is what
/// cross-compiles cleanly to static musl ARM, and Protect speaks classic TLS.
#[allow(deprecated)]
pub fn ring_provider() -> rustls::crypto::CryptoProvider {
    rustls::crypto::ring::default_provider()
}

/// Accepts any server certificate. Protect's is self-signed and we pin nothing
/// on it — the camera's OWN client cert is the identity Protect checks (it pins
/// that fingerprint). So this is not an auth downgrade for us.
#[derive(Debug)]
struct AcceptAnyServer;

impl rustls::client::danger::ServerCertVerifier for AcceptAnyServer {
    fn verify_server_cert(
        &self,
        _end: &rustls::pki_types::CertificateDer,
        _inter: &[rustls::pki_types::CertificateDer],
        _name: &rustls::pki_types::ServerName,
        _ocsp: &[u8],
        _now: rustls::pki_types::UnixTime,
    ) -> Result<rustls::client::danger::ServerCertVerified, rustls::Error> {
        Ok(rustls::client::danger::ServerCertVerified::assertion())
    }
    fn verify_tls12_signature(
        &self,
        _m: &[u8],
        _c: &rustls::pki_types::CertificateDer,
        _d: &rustls::DigitallySignedStruct,
    ) -> Result<rustls::client::danger::HandshakeSignatureValid, rustls::Error> {
        Ok(rustls::client::danger::HandshakeSignatureValid::assertion())
    }
    fn verify_tls13_signature(
        &self,
        _m: &[u8],
        _c: &rustls::pki_types::CertificateDer,
        _d: &rustls::DigitallySignedStruct,
    ) -> Result<rustls::client::danger::HandshakeSignatureValid, rustls::Error> {
        Ok(rustls::client::danger::HandshakeSignatureValid::assertion())
    }
    fn supported_verify_schemes(&self) -> Vec<rustls::SignatureScheme> {
        ring_provider()
            .signature_verification_algorithms
            .supported_schemes()
    }
}

/// Make a fresh client identity PEM: a P-256 PKCS#8 private key followed by a
/// self-signed certificate, CN=ringer, valid for ten years. Protect pins
/// its fingerprint at adoption, so this is only for a camera's first start
/// (and never for one already adopted).
pub fn generate_client_cert() -> Result<String> {
    use rcgen::{
        BasicConstraints, CertificateParams, DistinguishedName, DnType, IsCa, KeyPair,
        PKCS_ECDSA_P256_SHA256,
    };
    let now = time::OffsetDateTime::now_utc();
    let mut params = CertificateParams::default();
    params.distinguished_name = DistinguishedName::new();
    params.distinguished_name.push(DnType::CommonName, "ringer");
    params.not_before = now - time::Duration::hours(1);
    params.not_after = now + time::Duration::days(3650);
    // The old openssl `req -x509` output was CA:TRUE; keep the same shape.
    params.is_ca = IsCa::Ca(BasicConstraints::Unconstrained);
    let key =
        KeyPair::generate_for(&PKCS_ECDSA_P256_SHA256).context("generating the client key")?;
    let cert = params
        .self_signed(&key)
        .context("signing the client certificate")?;
    Ok(format!("{}{}", key.serialize_pem(), cert.pem()))
}

/// The certificate chain and private key in our identity's PEM.
pub fn load_identity(
    pem: &[u8],
) -> Result<(
    Vec<rustls::pki_types::CertificateDer<'static>>,
    rustls::pki_types::PrivateKeyDer<'static>,
)> {
    use rustls::pki_types::{pem::PemObject as _, CertificateDer, PrivateKeyDer};
    let certs = CertificateDer::pem_slice_iter(pem)
        .collect::<Result<Vec<_>, _>>()
        .context("parsing certs from PEM")?;
    anyhow::ensure!(!certs.is_empty(), "no certificate in cert PEM");
    let key = PrivateKeyDer::from_pem_slice(pem).context("reading the private key in cert PEM")?;
    Ok((certs, key))
}

/// rustls client config carrying our client identity (key+cert PEM) and
/// accepting any server cert. Ring provider, so it builds static for musl ARM.
pub fn build_tls(pem: &[u8]) -> Result<rustls::ClientConfig> {
    let (certs, key) = load_identity(pem)?;
    let provider = std::sync::Arc::new(ring_provider());
    rustls::ClientConfig::builder_with_provider(provider)
        .with_safe_default_protocol_versions()
        .context("rustls protocol versions")?
        .dangerous()
        .with_custom_certificate_verifier(std::sync::Arc::new(AcceptAnyServer))
        .with_client_auth_cert(certs, key)
        .context("installing client auth cert")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn generated_cert_is_accepted_by_build_tls() {
        let pem = generate_client_cert().unwrap();
        assert!(
            pem.starts_with("-----BEGIN PRIVATE KEY-----"),
            "key comes first in the PEM"
        );
        assert!(pem.contains("-----BEGIN CERTIFICATE-----"));
        build_tls(pem.as_bytes()).unwrap();
    }

    #[test]
    fn identity_needs_a_certificate_and_a_key() {
        let pem = generate_client_cert().unwrap();
        let at = pem.find("-----BEGIN CERTIFICATE-----").unwrap();
        let (key, cert) = pem.split_at(at);
        // Either order: openssl's own output has them both ways.
        for pem in [format!("{key}{cert}"), format!("{cert}{key}")] {
            assert_eq!(load_identity(pem.as_bytes()).unwrap().0.len(), 1);
        }
        assert!(load_identity(key.as_bytes()).is_err());
        assert!(load_identity(cert.as_bytes()).is_err());
        assert!(load_identity(b"").is_err());
    }
}
