/*
 * The UNO R4 WiFi's ESP32-S3 module, as the RA4M1 sees it: AT commands on
 * Serial2 (SCI1, inside the board). It answers the commands of the Arduino
 * WiFiS3 library in the format of Arduino's uno-r4-wifi-usb-bridge firmware
 * (0.6.x). Written here from that protocol; no code is taken from the
 * firmware. The network is the PC's own (Winsock): a sketch reaches the PC's
 * network and the internet, and a WiFiServer listens on 127.0.0.1.
 *
 * Options (-append): wifissid=<name> (only this network connects and is
 * found by a scan; empty: any name connects; spaces as %20), wifiport=<n>
 * (the first WiFiServer listens on this PC port instead of its own port),
 * wifiid=<part name> (the MAC address comes from it).
 * RA4M1_WIFI_TRACE=1: every command and answer on stderr.
 *
 * WiFiSSLClient: TLS 1.2 with Windows' SChannel; certificates are checked
 * against Windows' trusted roots (the module has its own bundle) or against
 * setCACert().
 *
 * Not modelled yet: client certificates (setEccSlot), multicast UDP, the
 * module's file system, Preferences, BLE (HCI), OTA, the software secure
 * element.
 *
 * Copyright (c) 2026 electronicstree.com
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/timer.h"
#include "ra4m1.h"

#ifndef _WIN32
#error "ra4m1_wifi.c uses Windows sockets"
#endif

/* QEMU renames these for its own file descriptors: here they are plain Winsock */
#undef socket
#undef connect
#undef bind
#undef listen
#undef accept
#undef send
#undef sendto
#undef recv
#undef recvfrom
#undef shutdown
#undef ioctlsocket
#undef getsockopt
#undef setsockopt
#undef getpeername
#undef getsockname
#undef close
#include <winsock2.h>
#include <ws2tcpip.h>
#define SECURITY_WIN32
#include <security.h>
#include <schannel.h>
#include <wincrypt.h>

#define FW_VERSION      "0.6.0"      /* WIFI_FIRMWARE_LATEST_VERSION of WiFiS3 1.6.0 */
#define NCLI            8
#define NSRV            4
#define NUDP            4
#define SOCK_SRVCLI     1000
#define SOCK_SSL        2000
#define RX_MAX          (64 * 1024)
#define UDP_MAX         1460
#define LINE_MAX        8192
#define JOIN_NS         (500 * 1000000LL)   /* sim time to join a network */
#define CONNECT_MS      3000
/* WiFiClientSecure waits 30 s for the connect and 120 s for the handshake; the
 * engine is frozen meanwhile and the model gives up after 60 s: 15 + 15 */
#define SSL_CONNECT_MS  15000
#define HANDSHAKE_MS    15000
#define DEFAULT_SSID    "Proteus-WiFi"

enum {
    ST_IDLE = 0, ST_NO_SSID = 1, ST_SCAN = 2, ST_CONNECTED = 3,
    ST_AP_LISTENING = 7, ST_AP_FAILED = 9
};
enum { M_RUN, M_READ, M_WRITE, M_TEST };
enum { RC_OK, RC_ERROR, RC_RAW };
enum { RAW_NONE, RAW_CLIENT, RAW_SERVER, RAW_UDP, RAW_CA };

struct Tls;

typedef struct Tcp {
    SOCKET fd;
    GByteArray *rx;         /* received data (decrypted for TLS) */
    bool eof;               /* the other side closed */
    struct sockaddr_in peer, local;
    struct Tls *tls;        /* WiFiSSLClient: this connection is TLS */
} Tcp;

/* WiFiSSLClient (socket 2000 + n): TLS with Windows' SChannel */
typedef struct Tls {
    Tcp t;
    CtxtHandle ctx;
    bool has_ctx;
    SecPkgContext_StreamSizes sizes;
    GByteArray *enc;        /* TLS records received, not yet decrypted */
    GByteArray *ca;         /* setCACert() PEM; empty: Windows' trusted roots */
} Tls;

typedef struct Udp {
    bool used;
    SOCKET lo;              /* bound to 127.0.0.1:port: packets from the PC */
    SOCKET out;             /* everything else (port given by Windows) */
    GByteArray *tx;
    struct sockaddr_in to;
    bool to_ok;
    GByteArray *rx;
    guint rx_pos;
    struct sockaddr_in from;
} Udp;

typedef struct Cmd {
    char name[64];
    int mode;
    GPtrArray *args;
    bool malformed;
} Cmd;

static struct {
    RA4M1 *s;
    bool trace;
    QEMUTimer *timer;
    GByteArray *line;
    GByteArray *out;
    guint out_pos;
    guint trace_from;       /* answer bytes of the current command start here */

    int raw_kind, raw_sock, raw_len;
    bool raw_ssl;
    GByteArray *raw;

    char ssid_opt[64];
    int port_opt;

    int mode, status;
    bool joining, sta_up, ap_up, static_ip;
    int64_t join_ns;
    char sta_ssid[64], ap_ssid[64], hostname[64];
    uint32_t ip[5];         /* ip, gateway, mask, dns1, dns2 */
    uint32_t ap_ip, ap_mask;
    uint8_t mac[6];

    bool cli_used[NCLI];
    Tcp cli[NCLI];
    bool srv_used[NSRV];
    SOCKET srv_fd[NSRV];
    int nsrv;
    Tcp sc[NCLI];           /* clients accepted by a server */
    int sc_server[NCLI];
    bool sc_accepted[NCLI];
    int last_sc;
    Udp udp[NUDP];
    bool ssl_used[NCLI];
    Tls ssl[NCLI];
} W;

/* ------------------------------------------------------------------ */
/* Answer bytes to the RA4M1, one UART frame each                      */

static void out_kick(void)
{
    if (W.out_pos < W.out->len && !timer_pending(W.timer)) {
        timer_mod(W.timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  ra4m1_sci_frame_ns(W.s, 1));
    }
}

static void out_tick(void *opaque)
{
    if (W.out_pos < W.out->len && ra4m1_sci_rx_ready(W.s, 1)) {
        ra4m1_sci_rx(W.s, 1, W.out->data[W.out_pos++]);
    }
    if (W.out_pos >= W.out->len) {
        g_byte_array_set_size(W.out, 0);
        W.out_pos = 0;
        W.trace_from = 0;
        return;
    }
    out_kick();
}

static void out(const void *p, size_t n)
{
    g_byte_array_append(W.out, p, n);
    out_kick();
}

static void outs(const char *str)
{
    out(str, strlen(str));
}

static void outf(const char *fmt, ...) G_GNUC_PRINTF(1, 2);
static void outf(const char *fmt, ...)
{
    va_list va;
    char *t;

    va_start(va, fmt);
    t = g_strdup_vprintf(fmt, va);
    va_end(va);
    outs(t);
    g_free(t);
}

static void prompt(Cmd *c)
{
    outs(c->name);
    outs(": ");
}

static void endl(void)
{
    outs("\r\n");
}

static void trace_text(const char *dir, const uint8_t *p, size_t n)
{
    GString *t = g_string_new(NULL);
    size_t i;

    for (i = 0; i < n && t->len < 300; i++) {
        if (p[i] == '\r') {
            g_string_append(t, "<CR>");
        } else if (p[i] == '\n') {
            g_string_append(t, "<LF>");
        } else if (p[i] < ' ' || p[i] > '~') {
            g_string_append_printf(t, "<%02X>", p[i]);
        } else {
            g_string_append_c(t, p[i]);
        }
    }
    fprintf(stderr, "[wifi] %.6f %s %s%s\n",
            qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / 1e9, dir, t->str,
            i < n ? " ..." : "");
    fflush(stderr);
    g_string_free(t, true);
}

static void trace_answer(void)
{
    if (W.trace && W.out->len > W.trace_from) {
        trace_text("<", W.out->data + W.trace_from, W.out->len - W.trace_from);
    }
    W.trace_from = W.out->len;
}

/* ------------------------------------------------------------------ */
/* Helpers                                                              */

static void ip_str(uint32_t ip, char *b, size_t n)
{
    snprintf(b, n, "%u.%u.%u.%u", ip >> 24, (ip >> 16) & 255, (ip >> 8) & 255,
             ip & 255);
}

static bool ip_parse(const char *t, uint32_t *ip)
{
    unsigned a, b, c, d;
    char end;

    if (sscanf(t, "%u.%u.%u.%u%c", &a, &b, &c, &d, &end) != 4 ||
        a > 255 || b > 255 || c > 255 || d > 255) {
        return false;
    }
    *ip = a << 24 | b << 16 | c << 8 | d;
    return true;
}

static void sa_str(const struct sockaddr_in *sa, char *b, size_t n)
{
    ip_str(ntohl(sa->sin_addr.s_addr), b, n);
}

static bool resolve(const char *host, struct sockaddr_in *sa)
{
    struct addrinfo hints = { 0 }, *res = NULL;

    hints.ai_family = AF_INET;
    if (getaddrinfo(host, NULL, &hints, &res) != 0 || !res) {
        return false;
    }
    memcpy(sa, res->ai_addr, sizeof(*sa));
    freeaddrinfo(res);
    return true;
}

static void set_nonblock(SOCKET fd)
{
    u_long one = 1;

    ioctlsocket(fd, FIONBIO, &one);
}

static void sock_close(SOCKET *fd)
{
    if (*fd != INVALID_SOCKET) {
        closesocket(*fd);
        *fd = INVALID_SOCKET;
    }
}

/* ------------------------------------------------------------------ */
/* TCP                                                                  */

static void tcp_close(Tcp *t)
{
    Tls *s = t->tls;

    if (s && s->has_ctx) {
        DeleteSecurityContext(&s->ctx);
        s->has_ctx = false;
    }
    if (s) {
        g_byte_array_set_size(s->enc, 0);
    }
    sock_close(&t->fd);
    g_byte_array_set_size(t->rx, 0);
    t->eof = false;
}

/* Plain socket send, waits up to 5 s when Windows' buffer is full */
static int sock_send(SOCKET fd, const uint8_t *p, int n)
{
    int sent = 0;

    while (fd != INVALID_SOCKET && sent < n) {
        int r = send(fd, (const char *)p + sent, n - sent, 0);

        if (r > 0) {
            sent += r;
        } else if (r < 0 && WSAGetLastError() == WSAEWOULDBLOCK) {
            fd_set w;
            struct timeval tv = { 5, 0 };

            FD_ZERO(&w);
            FD_SET(fd, &w);
            if (select(0, NULL, &w, NULL, &tv) <= 0) {
                break;
            }
        } else {
            break;
        }
    }
    return sent;
}

/* ------------------------------------------------------------------ */
/* TLS (WiFiSSLClient) with SChannel: TLS 1.2, like the module's mbedTLS */

static void tls_trace(const char *what, const char *host, SECURITY_STATUS st)
{
    if (W.trace) {
        fprintf(stderr, "[wifi] TLS %s %s: 0x%08lX%s\n", what, host,
                (unsigned long)st,
                st == (SECURITY_STATUS)SEC_E_UNTRUSTED_ROOT ? " (certificate not trusted)" :
                st == (SECURITY_STATUS)SEC_E_WRONG_PRINCIPAL ? " (certificate is for another name)" :
                st == (SECURITY_STATUS)SEC_E_CERT_EXPIRED ? " (certificate expired)" : "");
        fflush(stderr);
    }
}

static CredHandle *tls_cred(bool manual)
{
    static CredHandle cred[2];
    static bool ok[2];
    SCHANNEL_CRED sc = { 0 };
    TimeStamp ts;

    if (!ok[manual]) {
        sc.dwVersion = SCHANNEL_CRED_VERSION;
        sc.grbitEnabledProtocols = SP_PROT_TLS1_2_CLIENT;
        /* auto: the chain and the name checked against Windows' roots */
        sc.dwFlags = SCH_USE_STRONG_CRYPTO | SCH_CRED_NO_DEFAULT_CREDS |
                     (manual ? SCH_CRED_MANUAL_CRED_VALIDATION :
                               SCH_CRED_AUTO_CRED_VALIDATION);
        if (AcquireCredentialsHandleA(NULL, (SEC_CHAR *)UNISP_NAME_A,
                                      SECPKG_CRED_OUTBOUND, NULL, &sc, NULL,
                                      NULL, &cred[manual], &ts) != SEC_E_OK) {
            return NULL;
        }
        ok[manual] = true;
    }
    return &cred[manual];
}

/* setCACert(): the server's chain must end in one of these roots, and the
 * certificate must be for host (as mbedTLS checks it) */
static bool tls_check_ca(Tls *s, const char *host)
{
    PCCERT_CONTEXT remote = NULL;
    HCERTSTORE roots = NULL;
    HCERTCHAINENGINE engine = NULL;
    PCCERT_CHAIN_CONTEXT chain = NULL;
    CERT_CHAIN_ENGINE_CONFIG cfg = { 0 };
    CERT_CHAIN_PARA para = { 0 };
    gchar *pem = g_strndup((const char *)s->ca->data, s->ca->len);
    const char *p, *e;
    bool ok = false;

    if (QueryContextAttributesA(&s->ctx, SECPKG_ATTR_REMOTE_CERT_CONTEXT,
                                &remote) != SEC_E_OK || !remote) {
        goto out;
    }
    roots = CertOpenStore(CERT_STORE_PROV_MEMORY, 0, 0, 0, NULL);
    if (!roots) {
        goto out;
    }
    for (p = strstr(pem, "-----BEGIN CERTIFICATE-----"); p;
         p = strstr(e, "-----BEGIN CERTIFICATE-----")) {
        static BYTE der[16384];
        DWORD n = sizeof(der);

        e = strstr(p, "-----END CERTIFICATE-----");
        if (!e) {
            break;
        }
        e += strlen("-----END CERTIFICATE-----");
        if (CryptStringToBinaryA(p, e - p, CRYPT_STRING_BASE64HEADER, der, &n,
                                 NULL, NULL)) {
            CertAddEncodedCertificateToStore(roots, X509_ASN_ENCODING, der, n,
                                             CERT_STORE_ADD_ALWAYS, NULL);
        }
    }
    cfg.cbSize = sizeof(cfg);
    cfg.hExclusiveRoot = roots;
    para.cbSize = sizeof(para);
    if (CertCreateCertificateChainEngine(&cfg, &engine) &&
        CertGetCertificateChain(engine, remote, NULL, remote->hCertStore,
                                &para, 0, NULL, &chain)) {
        SSL_EXTRA_CERT_CHAIN_POLICY_PARA ssl = { 0 };
        CERT_CHAIN_POLICY_PARA pp = { 0 };
        CERT_CHAIN_POLICY_STATUS ps = { 0 };
        WCHAR whost[256];

        MultiByteToWideChar(CP_UTF8, 0, host, -1, whost, 256);
        ssl.cbSize = sizeof(ssl);
        ssl.dwAuthType = AUTHTYPE_SERVER;
        ssl.pwszServerName = whost;
        pp.cbSize = sizeof(pp);
        pp.pvExtraPolicyPara = &ssl;
        ps.cbSize = sizeof(ps);
        ok = CertVerifyCertificateChainPolicy(CERT_CHAIN_POLICY_SSL, chain,
                                              &pp, &ps) && ps.dwError == 0;
        if (!ok) {
            tls_trace("setCACert check failed for", host, ps.dwError);
        }
    }
out:
    if (chain) {
        CertFreeCertificateChain(chain);
    }
    if (engine) {
        CertFreeCertificateChainEngine(engine);
    }
    if (roots) {
        CertCloseStore(roots, 0);
    }
    if (remote) {
        CertFreeCertificateContext(remote);
    }
    g_free(pem);
    return ok;
}

/* Sends a handshake token SChannel made, and frees it */
static bool tls_token(Tls *s, SecBuffer *b)
{
    bool ok = true;

    if (b->pvBuffer && b->cbBuffer) {
        ok = sock_send(s->t.fd, b->pvBuffer, b->cbBuffer) == (int)b->cbBuffer;
    }
    if (b->pvBuffer) {
        FreeContextBuffer(b->pvBuffer);
        b->pvBuffer = NULL;
    }
    return ok;
}

static bool tls_handshake(Tls *s, const char *host)
{
    const DWORD flags = ISC_REQ_SEQUENCE_DETECT | ISC_REQ_REPLAY_DETECT |
                        ISC_REQ_CONFIDENTIALITY | ISC_REQ_EXTENDED_ERROR |
                        ISC_REQ_ALLOCATE_MEMORY | ISC_REQ_STREAM;
    bool manual = s->ca->len > 0;
    CredHandle *cred = tls_cred(manual);
    int64_t deadline = g_get_monotonic_time() / 1000 + HANDSHAKE_MS;
    GByteArray *in = s->enc;
    SecBuffer ob[1];
    SecBufferDesc od = { SECBUFFER_VERSION, 1, ob };
    SECURITY_STATUS st;
    DWORD attr;
    TimeStamp ts;
    bool need_read = true;

    if (!cred) {
        tls_trace("no SChannel credentials for", host, 0);
        return false;
    }
    g_byte_array_set_size(in, 0);
    ob[0].BufferType = SECBUFFER_TOKEN;
    ob[0].cbBuffer = 0;
    ob[0].pvBuffer = NULL;
    st = InitializeSecurityContextA(cred, NULL, (SEC_CHAR *)host, flags, 0, 0,
                                    NULL, 0, &s->ctx, &od, &attr, &ts);
    if (st != SEC_I_CONTINUE_NEEDED) {
        tls_trace("start failed for", host, st);
        return false;
    }
    s->has_ctx = true;
    if (!tls_token(s, &ob[0])) {
        tls_trace("could not send the hello to", host, WSAGetLastError());
        return false;
    }
    for (;;) {
        SecBuffer ib[2];
        SecBufferDesc idesc = { SECBUFFER_VERSION, 2, ib };

        if (need_read) {
            uint8_t buf[16384];
            int r;

            for (;;) {
                int64_t left = deadline - g_get_monotonic_time() / 1000;
                fd_set rs;
                struct timeval tv;

                r = recv(s->t.fd, (char *)buf, sizeof(buf), 0);
                if (r >= 0 || WSAGetLastError() != WSAEWOULDBLOCK || left <= 0) {
                    break;
                }
                tv.tv_sec = left / 1000;
                tv.tv_usec = (left % 1000) * 1000;
                FD_ZERO(&rs);
                FD_SET(s->t.fd, &rs);
                if (select(0, &rs, NULL, NULL, &tv) <= 0) {
                    r = -1;
                    break;
                }
            }
            if (r <= 0) {
                tls_trace("handshake: no answer from", host, 0);
                return false;
            }
            g_byte_array_append(in, buf, r);
        }
        ib[0].BufferType = SECBUFFER_TOKEN;
        ib[0].cbBuffer = in->len;
        ib[0].pvBuffer = in->data;
        ib[1].BufferType = SECBUFFER_EMPTY;
        ib[1].cbBuffer = 0;
        ib[1].pvBuffer = NULL;
        ob[0].BufferType = SECBUFFER_TOKEN;
        ob[0].cbBuffer = 0;
        ob[0].pvBuffer = NULL;
        st = InitializeSecurityContextA(cred, &s->ctx, (SEC_CHAR *)host, flags,
                                        0, 0, &idesc, 0, NULL, &od, &attr, &ts);
        if (st == SEC_E_INCOMPLETE_MESSAGE) {
            need_read = true;
            continue;
        }
        if (!tls_token(s, &ob[0])) {
            tls_trace("could not send to", host, st);
            return false;
        }
        if (st == SEC_I_INCOMPLETE_CREDENTIALS) {
            need_read = false;      /* the server asks for a client certificate: go on without */
            continue;
        }
        if (st != SEC_E_OK && st != SEC_I_CONTINUE_NEEDED) {
            tls_trace("handshake failed with", host, st);
            return false;
        }
        if (ib[1].BufferType == SECBUFFER_EXTRA) {
            g_byte_array_remove_range(in, 0, in->len - ib[1].cbBuffer);
        } else {
            g_byte_array_set_size(in, 0);
        }
        if (st == SEC_E_OK) {
            break;              /* what is left in 'in' is the first application data */
        }
        need_read = in->len == 0;
    }
    QueryContextAttributesA(&s->ctx, SECPKG_ATTR_STREAM_SIZES, &s->sizes);
    return !manual || tls_check_ca(s, host);
}

/* Decrypts what has arrived into rx */
static void tls_pump(Tls *s)
{
    uint8_t buf[16384];

    while (s->t.fd != INVALID_SOCKET && s->has_ctx) {
        while (s->enc->len > 0 && !s->t.eof && s->t.rx->len < RX_MAX) {
            SecBuffer b[4];
            SecBufferDesc d = { SECBUFFER_VERSION, 4, b };
            SECURITY_STATUS st;
            guint extra = 0;
            int i;

            b[0].BufferType = SECBUFFER_DATA;
            b[0].cbBuffer = s->enc->len;
            b[0].pvBuffer = s->enc->data;
            for (i = 1; i < 4; i++) {
                b[i].BufferType = SECBUFFER_EMPTY;
                b[i].cbBuffer = 0;
                b[i].pvBuffer = NULL;
            }
            st = DecryptMessage(&s->ctx, &d, 0, NULL);
            if (st == SEC_E_INCOMPLETE_MESSAGE) {
                break;
            }
            if (st != SEC_E_OK) {
                /* SEC_I_CONTEXT_EXPIRED: the server closed the TLS session */
                s->t.eof = true;
                g_byte_array_set_size(s->enc, 0);
                break;
            }
            for (i = 1; i < 4; i++) {
                if (b[i].BufferType == SECBUFFER_DATA) {
                    g_byte_array_append(s->t.rx, b[i].pvBuffer, b[i].cbBuffer);
                } else if (b[i].BufferType == SECBUFFER_EXTRA) {
                    extra = b[i].cbBuffer;
                }
            }
            g_byte_array_remove_range(s->enc, 0, s->enc->len - extra);
        }
        if (s->t.eof || s->t.rx->len >= RX_MAX) {
            return;
        }
        {
            int n = recv(s->t.fd, (char *)buf, sizeof(buf), 0);

            if (n > 0) {
                g_byte_array_append(s->enc, buf, n);
                continue;
            }
            if (n == 0 || WSAGetLastError() != WSAEWOULDBLOCK) {
                s->t.eof = true;
            }
        }
        return;
    }
}

static int tls_send(Tls *s, const uint8_t *p, int n)
{
    int done = 0;

    while (s->has_ctx && done < n) {
        int chunk = MIN(n - done, (int)s->sizes.cbMaximumMessage);
        int hdr = s->sizes.cbHeader;
        uint8_t *buf = g_malloc(hdr + chunk + s->sizes.cbTrailer);
        SecBuffer b[4];
        SecBufferDesc d = { SECBUFFER_VERSION, 4, b };
        int len;
        bool ok;

        memcpy(buf + hdr, p + done, chunk);
        b[0].BufferType = SECBUFFER_STREAM_HEADER;
        b[0].cbBuffer = hdr;
        b[0].pvBuffer = buf;
        b[1].BufferType = SECBUFFER_DATA;
        b[1].cbBuffer = chunk;
        b[1].pvBuffer = buf + hdr;
        b[2].BufferType = SECBUFFER_STREAM_TRAILER;
        b[2].cbBuffer = s->sizes.cbTrailer;
        b[2].pvBuffer = buf + hdr + chunk;
        b[3].BufferType = SECBUFFER_EMPTY;
        b[3].cbBuffer = 0;
        b[3].pvBuffer = NULL;
        if (EncryptMessage(&s->ctx, 0, &d, 0) != SEC_E_OK) {
            g_free(buf);
            break;
        }
        len = b[0].cbBuffer + b[1].cbBuffer + b[2].cbBuffer;
        ok = sock_send(s->t.fd, buf, len) == len;
        g_free(buf);
        if (!ok) {
            break;
        }
        done += chunk;
    }
    return done;
}

/* ------------------------------------------------------------------ */
/* TCP connections (plain or TLS)                                       */

/* Moves what the socket has into rx */
static void tcp_pump(Tcp *t)
{
    uint8_t buf[4096];

    if (t->tls) {
        tls_pump(t->tls);
        return;
    }
    while (t->fd != INVALID_SOCKET && !t->eof && t->rx->len < RX_MAX) {
        int n = recv(t->fd, (char *)buf, sizeof(buf), 0);

        if (n > 0) {
            g_byte_array_append(t->rx, buf, n);
            continue;
        }
        if (n == 0 || WSAGetLastError() != WSAEWOULDBLOCK) {
            t->eof = true;
        }
        break;
    }
}

/* Still open, or data left to read (the close is seen after the last byte) */
static bool tcp_connected(Tcp *t)
{
    if (t->fd == INVALID_SOCKET) {
        return false;
    }
    tcp_pump(t);
    return !t->eof || t->rx->len > 0;
}

static int tcp_available(Tcp *t)
{
    tcp_pump(t);
    return t->rx->len;
}

static void tcp_names(Tcp *t)
{
    int n = sizeof(t->peer);

    getpeername(t->fd, (struct sockaddr *)&t->peer, &n);
    n = sizeof(t->local);
    getsockname(t->fd, (struct sockaddr *)&t->local, &n);
}

static bool tcp_connect(Tcp *t, const char *host, int port, int ms)
{
    struct sockaddr_in sa;
    SOCKET fd;
    BOOL one = TRUE;

    tcp_close(t);
    if (!resolve(host, &sa)) {
        return false;
    }
    sa.sin_port = htons(port);
    fd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (fd == INVALID_SOCKET) {
        return false;
    }
    set_nonblock(fd);
    if (connect(fd, (struct sockaddr *)&sa, sizeof(sa)) != 0) {
        fd_set w, e;
        struct timeval tv = { ms / 1000, (ms % 1000) * 1000 };

        if (WSAGetLastError() != WSAEWOULDBLOCK) {
            closesocket(fd);
            return false;
        }
        FD_ZERO(&w);
        FD_ZERO(&e);
        FD_SET(fd, &w);
        FD_SET(fd, &e);
        if (select(0, NULL, &w, &e, &tv) <= 0 || !FD_ISSET(fd, &w)) {
            if (W.trace) {
                fprintf(stderr, "[wifi] TCP connect to %s:%d: no answer in %d ms\n",
                        host, port, ms);
            }
            closesocket(fd);
            return false;
        }
    }
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, (char *)&one, sizeof(one));
    t->fd = fd;
    tcp_names(t);
    if (t->tls && !tls_handshake(t->tls, host)) {
        tcp_close(t);
        return false;
    }
    return true;
}

static int tcp_send(Tcp *t, const uint8_t *p, int n)
{
    return t->tls ? tls_send(t->tls, p, n) : sock_send(t->fd, p, n);
}

/*
 * sock as the sketch numbers it: 0..7 client, 1000+ a server's client,
 * 2000+ an SSL client. ssl: the command is one of the +SSL... commands, which
 * take only SSL sockets (and the others only the rest), as in the firmware.
 */
static Tcp *client_of(int sock, int *del, bool ssl)
{
    *del = -1;
    if (ssl) {
        sock -= SOCK_SSL;
        if (sock < 0 || sock >= NCLI || !W.ssl_used[sock]) {
            return NULL;
        }
        *del = sock;
        return &W.ssl[sock].t;
    }
    if (sock >= SOCK_SSL) {
        return NULL;
    }
    if (sock >= SOCK_SRVCLI) {
        sock -= SOCK_SRVCLI;
        return sock < NCLI ? &W.sc[sock] : NULL;
    }
    if (sock < 0 || sock >= NCLI || !W.cli_used[sock]) {
        return NULL;
    }
    *del = sock;
    return &W.cli[sock];
}

/* ------------------------------------------------------------------ */
/* UDP                                                                  */

static void udp_stop(Udp *u)
{
    sock_close(&u->lo);
    sock_close(&u->out);
    g_byte_array_set_size(u->tx, 0);
    g_byte_array_set_size(u->rx, 0);
    u->rx_pos = 0;
    u->to_ok = false;
    u->used = false;
}

static bool udp_begin(Udp *u, int port)
{
    struct sockaddr_in sa = { 0 };

    u->lo = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    u->out = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (u->lo == INVALID_SOCKET || u->out == INVALID_SOCKET) {
        udp_stop(u);
        return false;
    }
    sa.sin_family = AF_INET;
    sa.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    sa.sin_port = htons(port);
    if (bind(u->lo, (struct sockaddr *)&sa, sizeof(sa)) != 0) {
        fprintf(stderr, "[wifi] UDP port %d: 127.0.0.1:%d is in use on the "
                "PC, packets from the PC will not arrive\n", port, port);
        sock_close(&u->lo);
    } else {
        set_nonblock(u->lo);
    }
    set_nonblock(u->out);
    u->used = true;
    return true;
}

static int udp_parse(Udp *u)
{
    uint8_t buf[2048];
    SOCKET fds[2] = { u->lo, u->out };
    int i;

    g_byte_array_set_size(u->rx, 0);
    u->rx_pos = 0;
    for (i = 0; i < 2; i++) {
        int len = sizeof(u->from);
        int n;

        if (fds[i] == INVALID_SOCKET) {
            continue;
        }
        n = recvfrom(fds[i], (char *)buf, sizeof(buf), 0,
                     (struct sockaddr *)&u->from, &len);
        if (n > 0) {
            g_byte_array_append(u->rx, buf, n);
            return n;
        }
    }
    return 0;
}

static bool udp_send(Udp *u)
{
    SOCKET fd = u->out;
    int n;

    if (!u->to_ok) {
        return false;
    }
    if ((ntohl(u->to.sin_addr.s_addr) >> 24) == 127 && u->lo != INVALID_SOCKET) {
        fd = u->lo;     /* to the PC: from the sketch's own port */
    }
    n = sendto(fd, (const char *)u->tx->data, u->tx->len, 0,
               (struct sockaddr *)&u->to, sizeof(u->to));
    g_byte_array_set_size(u->tx, 0);
    return n >= 0;
}

static Udp *udp_of(Cmd *c);

/* ------------------------------------------------------------------ */
/* Wi-Fi state                                                          */

static void join_update(void)
{
    if (W.joining &&
        qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) >= W.join_ns) {
        W.joining = false;
        W.sta_up = true;
        W.status = ST_CONNECTED;
        if (!W.static_ip) {
            W.ip[0] = 0xC0A80132;   /* 192.168.1.50 */
            W.ip[1] = 0xC0A80101;   /* 192.168.1.1 */
            W.ip[2] = 0xFFFFFF00;
            W.ip[3] = 0xC0A80101;
            W.ip[4] = 0x08080808;
        }
    }
}

static void sta_down(void)
{
    W.joining = false;
    W.sta_up = false;
    W.sta_ssid[0] = 0;
    if (!W.static_ip) {
        memset(W.ip, 0, sizeof(W.ip));
    }
}

static void close_all(void)
{
    int i;

    for (i = 0; i < NCLI; i++) {
        tcp_close(&W.cli[i]);
        W.cli_used[i] = false;
        tcp_close(&W.sc[i]);
    }
    for (i = 0; i < NSRV; i++) {
        sock_close(&W.srv_fd[i]);
        W.srv_used[i] = false;
    }
    for (i = 0; i < NUDP; i++) {
        udp_stop(&W.udp[i]);
    }
    for (i = 0; i < NCLI; i++) {
        tcp_close(&W.ssl[i].t);
        W.ssl_used[i] = false;
        g_byte_array_set_size(W.ssl[i].ca, 0);
    }
    W.nsrv = 0;
    W.last_sc = 0;
}

static bool can_net(void)
{
    join_update();
    return W.sta_up;
}

/* ------------------------------------------------------------------ */
/* Commands                                                             */

#define ARGC        ((int)c->args->len)
#define ARG(i)      ((const char *)g_ptr_array_index(c->args, (i)))

static bool arg_int(Cmd *c, int i, int *v)
{
    if (i >= ARGC || !ARG(i)[0]) {
        return false;
    }
    *v = atoi(ARG(i));
    return true;
}

static bool arg_sock(Cmd *c, int *sock)
{
    return ARGC == 1 && arg_int(c, 0, sock);
}

static int c_ok(Cmd *c)
{
    return RC_OK;
}

static int c_cmd(Cmd *c)
{
    if (c->mode != M_READ) {
        return RC_ERROR;
    }
    prompt(c);
    outs("<test>");
    endl();
    return RC_OK;
}

static int c_fwversion(Cmd *c)
{
    if (c->mode != M_READ) {
        return RC_ERROR;
    }
    prompt(c);
    outs(FW_VERSION);
    endl();
    return RC_OK;
}

static int c_fwversion_u32(Cmd *c)
{
    static const uint8_t v[4] = { 0, 6, 0, 0 };

    if (c->mode != M_READ) {
        return RC_ERROR;
    }
    prompt(c);
    out(v, sizeof(v));
    endl();
    return RC_OK;
}

static int c_softreset(Cmd *c)
{
    if (c->mode != M_RUN) {
        return RC_ERROR;
    }
    close_all();
    W.static_ip = false;
    sta_down();
    W.ap_up = false;
    W.status = ST_IDLE;
    prompt(c);
    endl();
    return RC_OK;
}

static int c_reset(Cmd *c)
{
    if (c->mode != M_RUN) {
        return RC_ERROR;
    }
    close_all();
    W.static_ip = false;
    sta_down();
    W.ap_up = false;
    W.status = ST_IDLE;
    return RC_OK;
}

static int c_gettime(Cmd *c)
{
    if (c->mode != M_WRITE) {
        return RC_ERROR;
    }
    prompt(c);
    outf("%lu", can_net() ? (unsigned long)time(NULL) : 0ul);
    endl();
    return RC_OK;
}

typedef HANDLE (WINAPI *IcmpCreateFileFn)(void);
typedef BOOL (WINAPI *IcmpCloseHandleFn)(HANDLE);
typedef DWORD (WINAPI *IcmpSendEchoFn)(HANDLE, ULONG, LPVOID, WORD, LPVOID,
                                        LPVOID, DWORD, DWORD);

/* Windows' own ping (iphlpapi.dll, loaded when first needed) */
static int ping_host(const char *host, int ttl, int count, double *avg)
{
    static HMODULE dll;
    static IcmpCreateFileFn create;
    static IcmpCloseHandleFn closeh;
    static IcmpSendEchoFn echo;
    struct sockaddr_in sa;
    struct { UCHAR ttl, tos, flags, size; PUCHAR data; } opt = { 0 };
    ULONG reply[48];
    char payload[32] = "UNO R4 WiFi ping";
    HANDLE h;
    int i, ok = 0;
    double sum = 0;

    if (!dll) {
        dll = LoadLibraryA("iphlpapi.dll");
        if (dll) {
            create = (IcmpCreateFileFn)(void *)GetProcAddress(dll, "IcmpCreateFile");
            closeh = (IcmpCloseHandleFn)(void *)GetProcAddress(dll, "IcmpCloseHandle");
            echo = (IcmpSendEchoFn)(void *)GetProcAddress(dll, "IcmpSendEcho");
        }
    }
    if (!create || !closeh || !echo) {
        return -4;
    }
    if (!resolve(host, &sa)) {
        return -3;
    }
    h = create();
    if (h == INVALID_HANDLE_VALUE) {
        return -4;
    }
    opt.ttl = ttl > 0 && ttl < 256 ? ttl : 64;
    for (i = 0; i < count; i++) {
        /* ICMP_ECHO_REPLY: address, status, round trip time (ms), ... */
        if (echo(h, sa.sin_addr.s_addr, payload, sizeof(payload), &opt, reply,
                 sizeof(reply), 1000) > 0 && ((ULONG *)reply)[1] == 0) {
            ok++;
            sum += ((ULONG *)reply)[2];
        }
    }
    closeh(h);
    if (!ok) {
        return -2;
    }
    *avg = sum / ok;
    return 1;
}

static int c_ping(Cmd *c)
{
    int ttl, count, r;
    double avg = 0;

    if (c->mode != M_WRITE || ARGC != 4 || !ARG(1)[0] ||
        !arg_int(c, 2, &ttl) || !arg_int(c, 3, &count)) {
        return RC_ERROR;
    }
    r = can_net() ? ping_host(ARG(1), ttl, count, &avg) : -4;
    prompt(c);
    if (r == 1) {
        outf("%.0f", avg);
    } else {
        outf("%d", r);
    }
    endl();
    return RC_OK;
}

/* --- station --- */

static const char *net_ssid(void)
{
    return W.ssid_opt[0] ? W.ssid_opt : DEFAULT_SSID;
}

static int c_scan(Cmd *c)
{
    GString *r;

    if (c->mode != M_RUN) {
        return RC_ERROR;
    }
    r = g_string_new(NULL);
    g_string_append_printf(r, "%s | 02:00:00:52:34:01 | -45 | 6 | WPA2\r\n",
                           net_ssid());
    prompt(c);
    outf("%u|", (unsigned)r->len);
    outs(r->str);
    g_string_free(r, true);
    W.status = ST_SCAN;     /* as the firmware does on its scan-done event */
    return RC_OK;
}

static int c_getstatus(Cmd *c)
{
    if (c->mode != M_READ) {
        return RC_ERROR;
    }
    join_update();
    prompt(c);
    outf("%d", W.status);
    endl();
    return RC_OK;
}

static int c_setip(Cmd *c)
{
    uint32_t v[5] = { 0 };
    int i;

    if (c->mode != M_WRITE || ARGC < 3 || ARGC > 5) {
        return RC_ERROR;
    }
    for (i = 0; i < ARGC; i++) {
        if (!ip_parse(ARG(i), &v[i])) {
            return RC_ERROR;
        }
    }
    memcpy(W.ip, v, sizeof(v));
    W.static_ip = v[0] != 0;
    prompt(c);
    endl();
    return RC_OK;
}

static int c_mode(Cmd *c)
{
    int m;

    if (c->mode == M_READ) {
        prompt(c);
        outf("%d\r\n", W.mode);
        endl();
        return RC_OK;
    }
    if (c->mode != M_WRITE || ARGC < 1 || ARGC > 2 || !arg_int(c, 0, &m) ||
        m < 0 || m > 3) {
        return RC_ERROR;
    }
    W.mode = m;
    if (!(m & 1)) {
        sta_down();
    }
    if (!(m & 2)) {
        W.ap_up = false;
    }
    prompt(c);
    endl();
    return RC_OK;
}

static int c_beginsta(Cmd *c)
{
    if (c->mode != M_WRITE || ARGC < 1 || ARGC > 2 || !ARG(0)[0] ||
        (ARGC == 2 && !ARG(1)[0])) {
        return RC_ERROR;
    }
    sta_down();
    W.mode |= 1;
    W.status = ST_IDLE;
    if (!W.ssid_opt[0] || !strcmp(ARG(0), W.ssid_opt)) {
        g_strlcpy(W.sta_ssid, ARG(0), sizeof(W.sta_ssid));
        W.joining = true;
        W.join_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + JOIN_NS;
    } else if (W.trace) {
        fprintf(stderr, "[wifi] network \"%s\" not found (WIFISSID is \"%s\")\n",
                ARG(0), W.ssid_opt);
    }
    prompt(c);
    outs("6");      /* WL_DISCONNECTED: what WiFi.begin() returns while joining */
    endl();
    return RC_OK;
}

static int c_reconnect(Cmd *c)
{
    if (c->mode == M_READ) {
        prompt(c);
        outs("1");
        endl();
        return RC_OK;
    }
    return c->mode == M_WRITE && ARGC == 1 && ARG(0)[0] ? RC_OK : RC_ERROR;
}

static int c_disconnect(Cmd *c)
{
    if (c->mode == M_RUN) {
        sta_down();
        W.status = ST_IDLE;
        prompt(c);
        endl();
        return RC_OK;
    }
    if (c->mode == M_WRITE && ARGC == 1 && ARG(0)[0]) {
        sta_down();
        W.status = ST_IDLE;
        return RC_OK;
    }
    return RC_ERROR;
}

static void mac_out(int last_add)
{
    outf("%02X:%02X:%02X:%02X:%02X:%02X", W.mac[0], W.mac[1], W.mac[2],
         W.mac[3], W.mac[4], (W.mac[5] + last_add) & 255);
}

static int c_macsta(Cmd *c)
{
    if (c->mode != M_READ) {
        return RC_ERROR;
    }
    prompt(c);
    mac_out(0);
    endl();
    return RC_OK;
}

static int c_autoconnect(Cmd *c)
{
    if (c->mode == M_WRITE) {
        return ARGC == 1 && ARG(0)[0] ? RC_OK : RC_ERROR;
    }
    if (c->mode == M_READ) {
        prompt(c);
        outs("1\r\n");
        return RC_OK;
    }
    return RC_ERROR;
}

static int c_ipsta(Cmd *c)
{
    int which;
    char b[20];

    if (c->mode != M_WRITE || ARGC != 1 || !arg_int(c, 0, &which) ||
        which < 0 || which > 4) {
        return RC_ERROR;
    }
    join_update();
    ip_str(W.sta_up || W.static_ip ? W.ip[which] : 0, b, sizeof(b));
    prompt(c);
    outs(b);
    outs("\r\n");
    endl();
    return RC_OK;
}

static int c_hostname(Cmd *c)
{
    if (c->mode == M_READ) {
        prompt(c);
        outs(W.hostname);
        endl();
        return RC_OK;
    }
    if (c->mode == M_WRITE && ARGC == 1 && ARG(0)[0]) {
        g_strlcpy(W.hostname, ARG(0), sizeof(W.hostname));
        prompt(c);
        endl();
        return RC_OK;
    }
    return RC_ERROR;
}

static int c_ipv6(Cmd *c)
{
    if (c->mode == M_READ) {
        prompt(c);
        outs("0000:0000:0000:0000:0000:0000:0000:0000\r\n");
        return RC_OK;
    }
    return c->mode == M_RUN ? RC_OK : RC_ERROR;
}

static int c_rssi(Cmd *c)
{
    if (c->mode != M_READ) {
        return RC_ERROR;
    }
    prompt(c);
    outs(can_net() ? "-45\r\n" : "0\r\n");
    return RC_OK;
}

static int c_ssid(Cmd *c)
{
    if (c->mode != M_READ) {
        return RC_ERROR;
    }
    join_update();
    prompt(c);
    outs(W.sta_up ? W.sta_ssid : "");
    outs("\r\n");
    return RC_OK;
}

static int c_bssid(Cmd *c)
{
    if (c->mode != M_READ) {
        return RC_ERROR;
    }
    prompt(c);
    outs(can_net() ? "02:00:00:52:34:01\r\n" : "00:00:00:00:00:00\r\n");
    return RC_OK;
}

/* --- soft access point --- */

static int c_beginsoftap(Cmd *c)
{
    const char *pass;
    bool ok;

    if (c->mode != M_WRITE || ARGC < 1 || ARGC > 5 || !ARG(0)[0]) {
        return RC_ERROR;
    }
    pass = ARGC > 1 ? ARG(1) : "";
    ok = !pass[0] || (strlen(pass) >= 8 && strlen(pass) <= 63);
    if (ok) {
        g_strlcpy(W.ap_ssid, ARG(0), sizeof(W.ap_ssid));
        W.ap_up = true;
        W.mode |= 2;
        W.status = ST_AP_LISTENING;
    } else {
        W.status = ST_AP_FAILED;
    }
    prompt(c);
    outs(ok ? "1" : "0");
    endl();
    return RC_OK;
}

static int c_disconnectsoftap(Cmd *c)
{
    if (c->mode == M_RUN) {
        W.ap_up = false;
        W.status = ST_IDLE;
        prompt(c);
        endl();
        return RC_OK;
    }
    if (c->mode == M_WRITE && ARGC == 1 && ARG(0)[0]) {
        W.ap_up = false;
        W.status = ST_IDLE;
        return RC_OK;
    }
    return RC_ERROR;
}

static int c_macsoftap(Cmd *c)
{
    if (c->mode != M_READ) {
        return RC_ERROR;
    }
    prompt(c);
    mac_out(1);
    endl();
    return RC_OK;
}

static int c_ipsoftap(Cmd *c)
{
    char b[20];

    if (c->mode != M_RUN) {
        return RC_ERROR;
    }
    ip_str(W.ap_up ? W.ap_ip : 0, b, sizeof(b));
    prompt(c);
    outs(b);
    outs("\r\n");
    return RC_OK;
}

static int c_softapssid(Cmd *c)
{
    if (c->mode != M_READ) {
        return RC_ERROR;
    }
    prompt(c);
    outs(W.ap_up ? W.ap_ssid : "");
    outs("\r\n");
    return RC_OK;
}

static int c_softapconfig(Cmd *c)
{
    uint32_t ip, gw, nm;

    if (c->mode != M_WRITE || ARGC != 3 || !ip_parse(ARG(0), &ip) ||
        !ip_parse(ARG(1), &gw) || !ip_parse(ARG(2), &nm)) {
        return RC_ERROR;
    }
    W.ap_ip = ip;
    W.ap_mask = nm;
    prompt(c);
    endl();
    return RC_OK;
}

/* --- TCP clients (the +SSL... commands share these handlers) --- */

static bool is_ssl(Cmd *c)
{
    return !strncmp(c->name, "+SSL", 4);
}

static int c_sslbeginclient(Cmd *c)
{
    int i;

    if (c->mode != M_RUN) {
        return RC_ERROR;
    }
    for (i = 0; i < NCLI; i++) {
        if (!W.ssl_used[i]) {
            W.ssl_used[i] = true;
            tcp_close(&W.ssl[i].t);
            g_byte_array_set_size(W.ssl[i].ca, 0);
            prompt(c);
            outf("%d", SOCK_SSL + i);
            endl();
            return RC_OK;
        }
    }
    return RC_ERROR;
}

/* sock[,size]: with a size, size bytes of PEM follow (setCACert); without,
 * the module's own root bundle: here Windows' trusted roots */
static int c_setcaroot(Cmd *c)
{
    int sock, del, size;

    if (c->mode != M_WRITE || ARGC < 1 || !arg_int(c, 0, &sock) ||
        !client_of(sock, &del, true)) {
        return RC_ERROR;
    }
    if (ARGC >= 2) {
        if (!arg_int(c, 1, &size) || size <= 0) {
            return RC_ERROR;
        }
        W.raw_kind = RAW_CA;
        W.raw_sock = sock;
        W.raw_len = size;
        return RC_RAW;
    }
    g_byte_array_set_size(W.ssl[sock - SOCK_SSL].ca, 0);
    prompt(c);
    return RC_OK;
}

static int c_beginclient(Cmd *c)
{
    int i;

    if (c->mode == M_RUN) {
        for (i = 0; i < NCLI; i++) {
            if (!W.cli_used[i]) {
                W.cli_used[i] = true;
                tcp_close(&W.cli[i]);
                prompt(c);
                outf("%d", i);
                endl();
                return RC_OK;
            }
        }
        return RC_ERROR;
    }
    if (c->mode == M_WRITE && arg_sock(c, &i) && i >= 0 && i < NCLI) {
        tcp_close(&W.cli[i]);
        W.cli_used[i] = true;
        prompt(c);
        endl();
        return RC_OK;
    }
    return RC_ERROR;
}

static int c_clientstate(Cmd *c)
{
    int sock, del;
    Tcp *t;
    char a[20];

    if (c->mode != M_WRITE || !arg_sock(c, &sock) ||
        !(t = client_of(sock, &del, is_ssl(c)))) {
        return RC_ERROR;
    }
    if (tcp_connected(t)) {
        sa_str(&t->peer, a, sizeof(a));
        prompt(c);
        outf("%s,%d,%d\r\n", a, ntohs(t->peer.sin_port),
             ntohs(t->local.sin_port));
        if (is_ssl(c)) {
            endl();
        }
    }
    return RC_OK;
}

static int c_clientconnect(Cmd *c)
{
    int sock, del, port, ms = is_ssl(c) ? SSL_CONNECT_MS : CONNECT_MS;
    Tcp *t;
    const char *base = c->name + (is_ssl(c) ? 4 : 1);  /* without "+" / "+SSL" */
    bool by_ip = !strcmp(base, "CLIENTCONNECTIP");
    uint32_t ip;

    if (c->mode != M_WRITE || ARGC < 3 ||
        (strcmp(base, "CLIENTCONNECT") && ARGC != 3) ||
        !arg_int(c, 0, &sock) || !(t = client_of(sock, &del, is_ssl(c))) ||
        !ARG(1)[0] || !arg_int(c, 2, &port)) {
        return RC_ERROR;
    }
    if (ARGC > 3) {
        int v;

        if (!arg_int(c, 3, &v)) {
            return RC_ERROR;
        }
        if (v > 0) {
            ms = v;
        }
    }
    if (by_ip && !ip_parse(ARG(1), &ip)) {
        return RC_ERROR;
    }
    if (!can_net() || !tcp_connect(t, ARG(1), port, ms)) {
        if (W.trace) {
            fprintf(stderr, "[wifi] connect to %s:%d failed%s\n", ARG(1), port,
                    W.sta_up ? "" : " (not connected to a network)");
        }
        return RC_ERROR;
    }
    prompt(c);
    endl();
    return RC_OK;
}

static int c_clientsend(Cmd *c)
{
    int sock, del, len;

    if (c->mode != M_WRITE || ARGC != 2 || !arg_int(c, 0, &sock) ||
        !client_of(sock, &del, is_ssl(c)) || !arg_int(c, 1, &len) || len <= 0) {
        return RC_ERROR;
    }
    W.raw_kind = RAW_CLIENT;
    W.raw_ssl = is_ssl(c);
    W.raw_sock = sock;
    W.raw_len = len;
    return RC_RAW;
}

static int c_clientclose(Cmd *c)
{
    int sock, del;
    Tcp *t;

    if (c->mode != M_WRITE || !arg_sock(c, &sock)) {
        return RC_ERROR;
    }
    t = client_of(sock, &del, is_ssl(c));
    if (t) {
        tcp_close(t);
        if (del >= 0 && is_ssl(c)) {
            W.ssl_used[del] = false;
            g_byte_array_set_size(W.ssl[del].ca, 0);
        } else if (del >= 0) {
            W.cli_used[del] = false;
        }
    }
    prompt(c);
    endl();
    return RC_OK;
}

static int c_ipclient(Cmd *c)
{
    int sock, del;
    Tcp *t;
    char a[20];

    if (c->mode != M_WRITE || !arg_sock(c, &sock)) {
        return RC_ERROR;
    }
    t = client_of(sock, &del, is_ssl(c));
    if (t && tcp_connected(t)) {
        join_update();
        ip_str(W.sta_up ? W.ip[0] : W.ap_ip, a, sizeof(a));
        prompt(c);
        outf("%s\r\n", a);
        if (is_ssl(c)) {
            endl();
        }
    }
    return RC_OK;
}

static int c_clientconnected(Cmd *c)
{
    int sock, del;
    Tcp *t;

    if (c->mode != M_WRITE || !arg_sock(c, &sock) ||
        !(t = client_of(sock, &del, is_ssl(c)))) {
        return RC_ERROR;
    }
    prompt(c);
    outs(tcp_connected(t) ? "1" : "0");
    endl();
    return RC_OK;
}

static int c_clientreceive(Cmd *c)
{
    int sock, del, want, n;
    Tcp *t;

    if (c->mode != M_WRITE || ARGC != 2 || !arg_int(c, 0, &sock) ||
        !(t = client_of(sock, &del, is_ssl(c))) || !arg_int(c, 1, &want) || want <= 0) {
        return RC_ERROR;
    }
    n = MIN(want, tcp_available(t));
    prompt(c);
    outf("%d|", n);
    out(t->rx->data, n);
    g_byte_array_remove_range(t->rx, 0, n);
    return RC_OK;
}

static int c_available(Cmd *c)
{
    int sock, del;
    Tcp *t;

    if (c->mode != M_WRITE || !arg_sock(c, &sock) ||
        !(t = client_of(sock, &del, is_ssl(c)))) {
        return RC_ERROR;
    }
    prompt(c);
    outf("%d", tcp_available(t));
    endl();
    return RC_OK;
}

static int c_clientstatus(Cmd *c)
{
    int sock, del;

    if (c->mode != M_WRITE || !arg_sock(c, &sock) || !client_of(sock, &del, is_ssl(c))) {
        return RC_ERROR;
    }
    prompt(c);
    endl();
    return RC_OK;
}

/* arduino-esp32 2.0.9: WiFiClient::flush() throws the received data away,
 * WiFiClientSecure::flush() does nothing */
static int c_flush(Cmd *c)
{
    int sock, del;
    Tcp *t;

    if (c->mode != M_WRITE || !arg_sock(c, &sock) ||
        !(t = client_of(sock, &del, is_ssl(c)))) {
        return RC_ERROR;
    }
    if (!is_ssl(c)) {
        tcp_pump(t);
        g_byte_array_set_size(t->rx, 0);
    }
    prompt(c);
    endl();
    return RC_OK;
}

static int c_remote(Cmd *c)
{
    int sock, del;
    Tcp *t;
    char a[20];

    if (c->mode != M_WRITE || !arg_sock(c, &sock) ||
        !(t = client_of(sock, &del, is_ssl(c)))) {
        return RC_ERROR;
    }
    prompt(c);
    if (strstr(c->name, "REMOTEIP")) {
        sa_str(&t->peer, a, sizeof(a));
        outs(t->fd != INVALID_SOCKET ? a : "0.0.0.0");
    } else {
        outf("%d", t->fd != INVALID_SOCKET ? ntohs(t->peer.sin_port) : 0);
    }
    endl();
    return RC_OK;
}

static int c_peek(Cmd *c)
{
    int sock, del;
    Tcp *t;

    if (c->mode != M_WRITE || !arg_sock(c, &sock) ||
        !(t = client_of(sock, &del, is_ssl(c)))) {
        return RC_ERROR;
    }
    prompt(c);
    outf("%d", tcp_available(t) ? t->rx->data[0] : -1);
    endl();
    return RC_OK;
}

static int c_hostbyname(Cmd *c)
{
    struct sockaddr_in sa;
    char a[20];

    if (c->mode != M_WRITE || ARGC != 1 || !ARG(0)[0] || !can_net() ||
        !resolve(ARG(0), &sa)) {
        return RC_ERROR;
    }
    sa_str(&sa, a, sizeof(a));
    prompt(c);
    outs(a);
    endl();
    return RC_OK;
}

/* --- TCP servers --- */

static bool server_listen(int i, int port)
{
    struct sockaddr_in sa = { 0 };
    int pc = W.port_opt > 0 ? W.port_opt + i : port;
    BOOL one = TRUE;
    SOCKET fd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);

    if (fd == INVALID_SOCKET) {
        return false;
    }
    setsockopt(fd, SOL_SOCKET, SO_EXCLUSIVEADDRUSE, (char *)&one, sizeof(one));
    sa.sin_family = AF_INET;
    sa.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    sa.sin_port = htons(pc);
    if (bind(fd, (struct sockaddr *)&sa, sizeof(sa)) != 0 ||
        listen(fd, 8) != 0) {
        fprintf(stderr, "[wifi] WiFiServer port %d: cannot listen on "
                "127.0.0.1:%d (in use on the PC?). Set WIFIPORT to a free "
                "port.\n", port, pc);
        fflush(stderr);
        closesocket(fd);
        return false;
    }
    set_nonblock(fd);
    W.srv_fd[i] = fd;
    fprintf(stderr, "[wifi] WiFiServer port %d: open http://127.0.0.1:%d on "
            "the PC\n", port, pc);
    fflush(stderr);
    return true;
}

static bool server_ok(Cmd *c, int *sock)
{
    return c->mode == M_WRITE && arg_sock(c, sock) && *sock >= 0 &&
           *sock < NSRV && W.srv_used[*sock];
}

/* A waiting connection of server srv into a free slot, or false */
static bool server_accept_into(int srv, int slot)
{
    SOCKET fd;
    BOOL one = TRUE;

    if (W.srv_fd[srv] == INVALID_SOCKET) {
        return false;
    }
    fd = accept(W.srv_fd[srv], NULL, NULL);
    if (fd == INVALID_SOCKET) {
        return false;
    }
    set_nonblock(fd);
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, (char *)&one, sizeof(one));
    tcp_close(&W.sc[slot]);
    W.sc[slot].fd = fd;
    tcp_names(&W.sc[slot]);
    W.sc_server[slot] = srv;
    return true;
}

static int c_beginserver(Cmd *c)
{
    int port, i;

    if (c->mode != M_WRITE || ARGC != 1 || !arg_int(c, 0, &port)) {
        return RC_ERROR;
    }
    if (W.nsrv >= NSRV) {
        return RC_ERROR;
    }
    for (i = 0; i < NSRV; i++) {
        if (!W.srv_used[i]) {
            W.srv_used[i] = true;
            W.nsrv++;
            server_listen(i, port);
            prompt(c);
            outf("%d", i);
            endl();
            return RC_OK;
        }
    }
    return RC_ERROR;
}

static int c_serveravailable(Cmd *c)
{
    int sock, i, found = -1, end;

    if (!server_ok(c, &sock)) {
        return RC_ERROR;
    }
    for (i = 0; i < NCLI; i++) {
        if (!tcp_connected(&W.sc[i])) {
            if (!server_accept_into(sock, i)) {
                break;
            }
            W.sc_accepted[i] = false;
        }
    }
    end = W.last_sc;
    do {
        Tcp *t = &W.sc[W.last_sc];

        if (tcp_connected(t) && W.sc_server[W.last_sc] == sock &&
            !W.sc_accepted[W.last_sc] && tcp_available(t) > 0) {
            found = W.last_sc;
            break;
        }
        W.last_sc = (W.last_sc + 1) % NCLI;
    } while (W.last_sc != end);
    W.last_sc = found < 0 ? 0 : found;
    prompt(c);
    outf("%d", found < 0 ? -1 : SOCK_SRVCLI + found);
    endl();
    return RC_OK;
}

static int c_serveraccept(Cmd *c)
{
    int sock, i, found = -1;

    if (!server_ok(c, &sock)) {
        return RC_ERROR;
    }
    for (i = 0; i < NCLI; i++) {
        if (!tcp_connected(&W.sc[i])) {
            if (server_accept_into(sock, i)) {
                W.sc_accepted[i] = true;
                found = i;
            }
            break;
        }
    }
    prompt(c);
    outf("%d", found < 0 ? -1 : SOCK_SRVCLI + found);
    endl();
    return RC_OK;
}

/* Like the firmware, the count of servers is not lowered: 4 begins in all */
static int c_serverend(Cmd *c)
{
    int sock;

    if (!server_ok(c, &sock)) {
        return RC_ERROR;
    }
    sock_close(&W.srv_fd[sock]);
    W.srv_used[sock] = false;
    prompt(c);
    endl();
    return RC_OK;
}

static int c_serverwrite(Cmd *c)
{
    int sock, len;

    if (c->mode != M_WRITE || ARGC != 2 || !arg_int(c, 0, &sock) ||
        sock < 0 || sock >= NSRV || !W.srv_used[sock] ||
        !arg_int(c, 1, &len) || len <= 0) {
        return RC_ERROR;
    }
    W.raw_kind = RAW_SERVER;
    W.raw_sock = sock;
    W.raw_len = len;
    return RC_RAW;
}

/* --- UDP --- */

static Udp *udp_of(Cmd *c)
{
    int sock;

    if (ARGC < 1 || !arg_int(c, 0, &sock) || sock < 0 || sock >= NUDP ||
        !W.udp[sock].used) {
        return NULL;
    }
    return &W.udp[sock];
}

static int c_udpbegin(Cmd *c)
{
    int port, i;
    uint32_t ip;

    if (c->mode != M_WRITE || ARGC < 1 || ARGC > 2 || !arg_int(c, 0, &port) ||
        (ARGC == 2 && !ip_parse(ARG(1), &ip))) {
        return RC_ERROR;
    }
    for (i = 0; i < NUDP; i++) {
        if (!W.udp[i].used) {
            if (!udp_begin(&W.udp[i], port)) {
                return RC_ERROR;
            }
            prompt(c);
            outf("%d", i);
            endl();
            return RC_OK;
        }
    }
    return RC_ERROR;
}

static int c_udpbeginpacket(Cmd *c)
{
    Udp *u;
    int port;
    uint32_t ip;

    if (c->mode != M_WRITE || !(u = udp_of(c))) {
        return RC_ERROR;
    }
    g_byte_array_set_size(u->tx, 0);
    if (!strcmp(c->name, "+UDPBEGINPACKET")) {
        /* answer to the sender of the last packet */
        if (ARGC != 1 || !u->from.sin_port) {
            return RC_ERROR;
        }
        u->to = u->from;
    } else {
        if (ARGC != 3 || !arg_int(c, 1, &port) || !ARG(2)[0]) {
            return RC_ERROR;
        }
        if (!strcmp(c->name, "+UDPBEGINPACKETIP")) {
            if (!ip_parse(ARG(2), &ip)) {
                return RC_ERROR;
            }
            memset(&u->to, 0, sizeof(u->to));
            u->to.sin_family = AF_INET;
            u->to.sin_addr.s_addr = htonl(ip);
        } else if (!can_net() || !resolve(ARG(2), &u->to)) {
            return RC_ERROR;
        }
        u->to.sin_port = htons(port);
    }
    u->to_ok = true;
    prompt(c);
    endl();
    return RC_OK;
}

static int c_udpendpacket(Cmd *c)
{
    Udp *u;

    if (c->mode != M_WRITE || ARGC != 1 || !(u = udp_of(c))) {
        return RC_ERROR;
    }
    if (!(ntohl(u->to.sin_addr.s_addr) >> 24 == 127 || can_net()) ||
        !udp_send(u)) {
        return RC_ERROR;
    }
    prompt(c);
    endl();
    return RC_OK;
}

static int c_udpwrite(Cmd *c)
{
    int len;

    if (c->mode != M_WRITE || ARGC != 2 || !udp_of(c) ||
        !arg_int(c, 1, &len) || len <= 0) {
        return RC_ERROR;
    }
    W.raw_kind = RAW_UDP;
    W.raw_sock = atoi(ARG(0));
    W.raw_len = len;
    return RC_RAW;
}

static int c_udpparse(Cmd *c)
{
    Udp *u;

    if (c->mode != M_WRITE || ARGC != 1 || !(u = udp_of(c))) {
        return RC_ERROR;
    }
    prompt(c);
    outf("%d", udp_parse(u));
    endl();
    return RC_OK;
}

static int c_udpavailable(Cmd *c)
{
    Udp *u;

    if (c->mode != M_WRITE || ARGC != 1 || !(u = udp_of(c))) {
        return RC_ERROR;
    }
    prompt(c);
    outf("%u", u->rx->len - u->rx_pos);
    endl();
    return RC_OK;
}

static int c_udpread(Cmd *c)
{
    Udp *u;
    int want, n;

    if (c->mode != M_WRITE || ARGC != 2 || !(u = udp_of(c)) ||
        !arg_int(c, 1, &want) || want <= 0) {
        return RC_ERROR;
    }
    n = MIN(want, (int)(u->rx->len - u->rx_pos));
    prompt(c);
    outf("%d|", n);
    out(u->rx->data + u->rx_pos, n);
    u->rx_pos += n;
    endl();
    return RC_OK;
}

static int c_udppeek(Cmd *c)
{
    Udp *u;

    if (c->mode != M_WRITE || ARGC != 1 || !(u = udp_of(c))) {
        return RC_ERROR;
    }
    prompt(c);
    outf("%d", u->rx_pos < u->rx->len ? u->rx->data[u->rx_pos] : -1);
    endl();
    return RC_OK;
}

static int c_udpflush(Cmd *c)
{
    Udp *u;

    if (c->mode != M_WRITE || ARGC != 1 || !(u = udp_of(c))) {
        return RC_ERROR;
    }
    g_byte_array_set_size(u->rx, 0);
    u->rx_pos = 0;
    prompt(c);
    endl();
    return RC_OK;
}

static int c_udpremote(Cmd *c)
{
    Udp *u;
    char a[20];

    if (c->mode != M_WRITE || ARGC != 1 || !(u = udp_of(c))) {
        return RC_ERROR;
    }
    prompt(c);
    if (!strcmp(c->name, "+UDPREMOTEIP")) {
        sa_str(&u->from, a, sizeof(a));
        outs(a);
    } else {
        outf("%d", ntohs(u->from.sin_port));
    }
    endl();
    return RC_OK;
}

static int c_udpstop(Cmd *c)
{
    Udp *u;

    if (c->mode != M_WRITE || ARGC != 1) {
        return RC_ERROR;
    }
    u = udp_of(c);
    if (u) {
        udp_stop(u);
    }
    prompt(c);
    endl();
    return RC_OK;
}

static const struct {
    const char *name;
    int (*fn)(Cmd *c);
} cmds[] = {
    { "+RESET", c_reset },
    { "+RESTARTBOOTLOADER", c_ok },
    { "+GMR", c_ok },
    { "+CMD", c_cmd },
    { "+FWVERSION", c_fwversion },
    { "+FWVERSION_U32", c_fwversion_u32 },
    { "+EXIT", c_ok },
    { "+SOFTRESETWIFI", c_softreset },
    { "+GETTIME", c_gettime },
    { "+PING", c_ping },
    { "+WIFISCAN", c_scan },
    { "+GETSTATUS", c_getstatus },
    { "+SETIP", c_setip },
    { "+WIFIMODE", c_mode },
    { "+BEGINSTA", c_beginsta },
    { "+RECONNECT", c_reconnect },
    { "+DISCONNECT", c_disconnect },
    { "+MACSTA", c_macsta },
    { "+AUTOCONNECT", c_autoconnect },
    { "+IPSTA", c_ipsta },
    { "+HOSTNAME", c_hostname },
    { "+IPV6", c_ipv6 },
    { "+GETRSSI", c_rssi },
    { "+GETSSID", c_ssid },
    { "+GETBSSID", c_bssid },
    { "+BEGINSOFTAP", c_beginsoftap },
    { "+DISCONNECTSOFTAP", c_disconnectsoftap },
    { "+MACSOFTAP", c_macsoftap },
    { "+IPSOFTAP", c_ipsoftap },
    { "+GETSOFTAPSSID", c_softapssid },
    { "+SOFTAPCONFIG", c_softapconfig },
    { "+BEGINCLIENT", c_beginclient },
    { "+CLIENTSTATE", c_clientstate },
    { "+CLIENTCONNECTIP", c_clientconnect },
    { "+CLIENTCONNECTNAME", c_clientconnect },
    { "+CLIENTCONNECT", c_clientconnect },
    { "+CLIENTSEND", c_clientsend },
    { "+CLIENTCLOSE", c_clientclose },
    { "+IPCLIENT", c_ipclient },
    { "+CLIENTCONNECTED", c_clientconnected },
    { "+CLIENTRECEIVE", c_clientreceive },
    { "+AVAILABLE", c_available },
    { "+CLIENTSTATUS", c_clientstatus },
    { "+FLUSH", c_flush },
    { "+REMOTEIP", c_remote },
    { "+REMOTEPORT", c_remote },
    { "+PEEK", c_peek },
    { "+HOSTBYNAME", c_hostbyname },
    { "+SSLBEGINCLIENT", c_sslbeginclient },
    { "+SETCAROOT", c_setcaroot },
    { "+SSLCLIENTSTATE", c_clientstate },
    { "+SSLCLIENTCONNECTNAME", c_clientconnect },
    { "+SSLCLIENTCONNECTIP", c_clientconnect },
    { "+SSLCLIENTCONNECT", c_clientconnect },
    { "+SSLCLIENTSEND", c_clientsend },
    { "+SSLCLIENTCLOSE", c_clientclose },
    { "+SSLIPCLIENT", c_ipclient },
    { "+SSLCLIENTCONNECTED", c_clientconnected },
    { "+SSLCLIENTRECEIVE", c_clientreceive },
    { "+SSLAVAILABLE", c_available },
    { "+SSLCLIENTSTATUS", c_clientstatus },
    { "+SSLCLIENTFLUSH", c_flush },
    { "+SSLREMOTEIP", c_remote },
    { "+SSLREMOTEPORT", c_remote },
    { "+SSLPEEK", c_peek },
    { "+BEGINSERVER", c_beginserver },
    { "+SERVERAVAILABLE", c_serveravailable },
    { "+SERVERACCEPT", c_serveraccept },
    { "+SERVEREND", c_serverend },
    { "+SERVERWRITE", c_serverwrite },
    { "+UDPBEGIN", c_udpbegin },
    { "+UDPBEGINPACKET", c_udpbeginpacket },
    { "+UDPBEGINPACKETIP", c_udpbeginpacket },
    { "+UDPBEGINPACKETADD", c_udpbeginpacket },
    { "+UDPENDPACKET", c_udpendpacket },
    { "+UDPWRITE", c_udpwrite },
    { "+UDPPARSE", c_udpparse },
    { "+UDPAVAILABLE", c_udpavailable },
    { "+UDPREAD", c_udpread },
    { "+UDPPEEK", c_udppeek },
    { "+UDPFLUSH", c_udpflush },
    { "+UDPREMOTEIP", c_udpremote },
    { "+UDPREMOTEPORT", c_udpremote },
    { "+UDPSTOP", c_udpstop },
};

/* ------------------------------------------------------------------ */
/* Command lines                                                        */

/*
 * "AT" + name, then '?' (read), '=' (write) or "=?" (test), then arguments
 * split by ',' ("..." keeps commas, '\' takes the next character as it is).
 */
static void parse(const uint8_t *b, size_t n, Cmd *c)
{
    GString *arg = NULL;
    bool quote = false, esc = false, in_args = false;
    size_t i, len = 0;

    c->name[0] = 0;
    c->mode = M_RUN;
    c->malformed = n < 2 || b[0] != 'A' || b[1] != 'T';
    if (c->malformed) {
        return;
    }
    for (i = 2; i < n; i++) {
        uint8_t ch = b[i];

        if (!in_args) {
            if (ch == '?') {
                if (c->mode == M_RUN) {
                    c->mode = M_READ;
                } else if (c->mode == M_WRITE) {
                    c->mode = M_TEST;
                } else {
                    c->malformed = true;
                    break;
                }
            } else if (ch == '=') {
                if (c->mode != M_RUN) {
                    c->malformed = true;
                    break;
                }
                c->mode = M_WRITE;
            } else if (ch == '\r' || ch == '\n') {
                /* nothing */
            } else if (c->mode == M_RUN) {
                if (len + 1 < sizeof(c->name)) {
                    c->name[len++] = ch;
                    c->name[len] = 0;
                }
            } else {
                in_args = true;
                arg = g_string_new(NULL);
                i--;
            }
            continue;
        }
        if (esc) {
            g_string_append_c(arg, ch);
            esc = false;
        } else if (ch == '\\') {
            esc = true;
        } else if (ch == '"') {
            quote = !quote;
        } else if (ch == ',' && !quote) {
            g_ptr_array_add(c->args, g_string_free(arg, false));
            arg = g_string_new(NULL);
        } else if (ch != '\r' && ch != '\n') {
            g_string_append_c(arg, ch);
        }
    }
    if (arg) {
        g_ptr_array_add(c->args, g_string_free(arg, false));
    }
}

static void finish(int r)
{
    if (r == RC_OK) {
        outs("OK\r\n");
    } else if (r == RC_ERROR) {
        outs("ERROR\r\n");
    }
    trace_answer();
}

static void run_line(const uint8_t *b, size_t n)
{
    Cmd c = { .args = g_ptr_array_new_with_free_func(g_free) };
    int r = RC_ERROR;
    unsigned i;

    if (W.trace) {
        trace_text(">", b, n);
    }
    W.trace_from = W.out->len;
    parse(b, n, &c);
    if (c.malformed) {
        r = RC_ERROR;
    } else if (!c.name[0]) {
        r = RC_OK;
    } else {
        for (i = 0; i < ARRAY_SIZE(cmds); i++) {
            if (!strcmp(cmds[i].name, c.name)) {
                r = cmds[i].fn(&c);
                break;
            }
        }
        if (i == ARRAY_SIZE(cmds) && W.trace) {
            fprintf(stderr, "[wifi] %s is not modelled: ERROR\n", c.name);
        }
    }
    g_ptr_array_free(c.args, true);
    if (r == RC_RAW) {
        g_byte_array_set_size(W.raw, 0);
        return;
    }
    finish(r);
}

/* All raw bytes of a send command are here */
static void run_raw(void)
{
    int r = RC_OK, i;
    uint8_t *p = W.raw->data;
    int n = W.raw->len;
    int del;

    if (W.trace) {
        trace_text("> data", p, n);
    }
    W.trace_from = W.out->len;
    switch (W.raw_kind) {
    case RAW_CLIENT: {
        Tcp *t = client_of(W.raw_sock, &del, W.raw_ssl);

        if (!t || tcp_send(t, p, n) < n) {
            r = RC_ERROR;
        }
        break;
    }
    case RAW_SERVER:
        for (i = 0; i < NCLI; i++) {
            if (W.sc_server[i] == W.raw_sock && !W.sc_accepted[i] &&
                tcp_connected(&W.sc[i])) {
                tcp_send(&W.sc[i], p, n);
            }
        }
        break;
    case RAW_UDP: {
        Udp *u = &W.udp[W.raw_sock];

        if (!u->used || u->tx->len + n > UDP_MAX) {
            r = RC_ERROR;
        } else {
            g_byte_array_append(u->tx, p, n);
        }
        break;
    }
    case RAW_CA: {
        Tcp *t = client_of(W.raw_sock, &del, true);

        if (t) {
            g_byte_array_set_size(t->tls->ca, 0);
            g_byte_array_append(t->tls->ca, p, n);
        } else {
            r = RC_ERROR;
        }
        break;
    }
    }
    W.raw_kind = RAW_NONE;
    W.raw_ssl = false;
    g_byte_array_set_size(W.raw, 0);
    finish(r);
}

/* A byte the RA4M1 sent on SCI1 */
void ra4m1_wifi_rx(RA4M1 *s, uint8_t byte)
{
    if (W.raw_kind != RAW_NONE) {
        g_byte_array_append(W.raw, &byte, 1);
        if ((int)W.raw->len >= W.raw_len) {
            run_raw();
        }
        return;
    }
    if (W.line->len < LINE_MAX) {
        g_byte_array_append(W.line, &byte, 1);
    }
    if (byte == '\n') {
        run_line(W.line->data, W.line->len - 1);
        g_byte_array_set_size(W.line, 0);
    }
}

/* ------------------------------------------------------------------ */

void ra4m1_wifi_reset(RA4M1 *s)
{
    if (!W.timer) {
        return;
    }
    timer_del(W.timer);
    g_byte_array_set_size(W.out, 0);
    g_byte_array_set_size(W.line, 0);
    g_byte_array_set_size(W.raw, 0);
    W.out_pos = W.trace_from = 0;
    W.raw_kind = RAW_NONE;
    close_all();
    W.static_ip = false;
    sta_down();
    W.ap_up = false;
    W.mode = 1;
    W.status = ST_IDLE;
    W.ap_ip = 0xC0A80401;       /* 192.168.4.1 */
    W.ap_mask = 0xFFFFFF00;
    snprintf(W.hostname, sizeof(W.hostname), "esp32s3-%02X%02X%02X",
             W.mac[3], W.mac[4], W.mac[5]);
}

/* The value of "key=" in the command line, up to the next space */
static void option(const char *cmd, const char *key, char *v, size_t n)
{
    const char *p = cmd ? strstr(cmd, key) : NULL;
    size_t k = 0;

    v[0] = 0;
    if (!p) {
        return;
    }
    for (p += strlen(key); *p && *p != ' ' && k + 1 < n; p++) {
        if (p[0] == '%' && g_ascii_isxdigit(p[1]) && g_ascii_isxdigit(p[2])) {
            v[k++] = g_ascii_xdigit_value(p[1]) * 16 + g_ascii_xdigit_value(p[2]);
            p += 2;
        } else {
            v[k++] = *p;
        }
    }
    v[k] = 0;
}

void ra4m1_wifi_init(RA4M1 *s, const char *cmdline)
{
    WSADATA wsa;
    char port[16], tag[64];
    guint h;
    int i;

    WSAStartup(MAKEWORD(2, 2), &wsa);
    W.s = s;
    W.trace = getenv("RA4M1_WIFI_TRACE") && atoi(getenv("RA4M1_WIFI_TRACE"));
    W.timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, out_tick, NULL);
    W.line = g_byte_array_new();
    W.out = g_byte_array_new();
    W.raw = g_byte_array_new();
    for (i = 0; i < NCLI; i++) {
        W.cli[i].fd = W.sc[i].fd = INVALID_SOCKET;
        W.cli[i].rx = g_byte_array_new();
        W.sc[i].rx = g_byte_array_new();
        W.sc_server[i] = -1;
    }
    for (i = 0; i < NCLI; i++) {
        W.ssl[i].t.fd = INVALID_SOCKET;
        W.ssl[i].t.rx = g_byte_array_new();
        W.ssl[i].t.tls = &W.ssl[i];
        W.ssl[i].enc = g_byte_array_new();
        W.ssl[i].ca = g_byte_array_new();
    }
    for (i = 0; i < NSRV; i++) {
        W.srv_fd[i] = INVALID_SOCKET;
    }
    for (i = 0; i < NUDP; i++) {
        W.udp[i].lo = W.udp[i].out = INVALID_SOCKET;
        W.udp[i].tx = g_byte_array_new();
        W.udp[i].rx = g_byte_array_new();
    }
    option(cmdline, "wifissid=", W.ssid_opt, sizeof(W.ssid_opt));
    option(cmdline, "wifiport=", port, sizeof(port));
    W.port_opt = atoi(port);
    option(cmdline, "wifiid=", tag, sizeof(tag));       /* the part name */
    if (!tag[0]) {
        option(cmdline, "link=", tag, sizeof(tag));
    }

    /* Espressif's prefix; the rest from the part name: two boards differ,
     * and a board keeps its MAC from run to run */
    h = g_str_hash(tag);
    W.mac[0] = 0x34;
    W.mac[1] = 0x85;
    W.mac[2] = 0x18;
    W.mac[3] = h >> 16;
    W.mac[4] = h >> 8;
    W.mac[5] = h & 0xFE;
    ra4m1_wifi_reset(s);
}
