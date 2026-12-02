/*
 * shini_gw - Leitor do autoloader Shini SAL-810G (Modbus-RTU / RS485)
 *            com servidor OPC-UA e pagina web, SOMENTE LEITURA.
 *
 * Seguranca:
 *  - So envia a funcao Modbus 0x03 (leitura). Nao existe nenhuma funcao de
 *    escrita no codigo. O registrador 15 (liga/desliga) e o 38 nunca sao lidos
 *    nem escritos.
 *  - Todos os nos OPC-UA sao criados com acesso somente leitura.
 *  - A pagina web so responde GET.
 *
 * Uso: shini_gw [-d /dev/ttyS4] [-b 9600] [-s 1] [-o 4841] [-w 8081] [-i 2000]
 */
#include "open62541.h"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#define NREGS 40

/* ---------------- configuracao ---------------- */
static const char *cfg_dev = "/dev/ttyS4";
static int cfg_baud = 9600;
static int cfg_slave = 1;
static int cfg_opc_port = 4841;
static int cfg_http_port = 8081;
static int cfg_interval_ms = 2000;

/* ---------------- estado compartilhado ---------------- */
typedef struct {
    uint16_t regs[NREGS];
    uint8_t valid[NREGS];
    int online;
    unsigned long ok_count;
    unsigned long err_count;
    time_t last_ok;        /* relogio do gateway (pode estar errado) */
    unsigned long uptime_last_ok; /* segundos desde que o programa iniciou */
    char last_error[96];
} State;

static State st;
static pthread_mutex_t st_mx = PTHREAD_MUTEX_INITIALIZER;
static volatile UA_Boolean running = true;
static time_t start_time;

static void stop_handler(int sig) { (void)sig; running = false; }

/* Blocos lidos (evita 15 e 38, que sao de escrita, e os enderecos vazios 28/33) */
typedef struct { int start, count; } Block;
static const Block blocks[] = { {0, 15}, {16, 12}, {29, 4}, {34, 4} };
#define NBLOCKS (int)(sizeof(blocks) / sizeof(blocks[0]))

/* ---------------- Modbus RTU (somente funcao 03) ---------------- */
static uint16_t crc16(const uint8_t *p, int n) {
    uint16_t c = 0xFFFF;
    for (int i = 0; i < n; i++) {
        c ^= p[i];
        for (int b = 0; b < 8; b++) c = (c & 1) ? (c >> 1) ^ 0xA001 : c >> 1;
    }
    return c;
}

static speed_t baud_const(int b) {
    switch (b) {
    case 2400: return B2400; case 4800: return B4800; case 9600: return B9600;
    case 19200: return B19200; case 38400: return B38400; case 57600: return B57600;
    case 115200: return B115200; default: return B9600;
    }
}

static int serial_open(void) {
    int fd = open(cfg_dev, O_RDWR | O_NOCTTY);
    if (fd < 0) return -1;
    struct termios t;
    if (tcgetattr(fd, &t) != 0) { close(fd); return -1; }
    cfmakeraw(&t);
    t.c_cflag &= ~(PARENB | CSTOPB | CSIZE | CRTSCTS);
    t.c_cflag |= CS8 | CLOCAL | CREAD;
    t.c_iflag &= ~(IXON | IXOFF | IXANY);
    t.c_cc[VMIN] = 0;
    t.c_cc[VTIME] = 0;
    cfsetispeed(&t, baud_const(cfg_baud));
    cfsetospeed(&t, baud_const(cfg_baud));
    if (tcsetattr(fd, TCSANOW, &t) != 0) { close(fd); return -1; }
    tcflush(fd, TCIOFLUSH);
    return fd;
}

static int read_exact(int fd, uint8_t *buf, int want, int timeout_ms) {
    int got = 0;
    while (got < want) {
        fd_set rf; FD_ZERO(&rf); FD_SET(fd, &rf);
        struct timeval tv = { timeout_ms / 1000, (timeout_ms % 1000) * 1000 };
        int r = select(fd + 1, &rf, NULL, NULL, &tv);
        if (r <= 0) return got; /* timeout */
        int n = (int)read(fd, buf + got, (size_t)(want - got));
        if (n <= 0) return got;
        got += n;
        timeout_ms = 100; /* depois do primeiro byte, espera curta entre bytes */
    }
    return got;
}

/* Le 'count' registradores a partir de 'start'. Retorna 0 se ok. */
static int mb_read(int fd, int start, int count, uint16_t *out, char *err, size_t errlen) {
    uint8_t req[8];
    req[0] = (uint8_t)cfg_slave;
    req[1] = 0x03; /* UNICA funcao usada: Read Holding Registers */
    req[2] = (uint8_t)(start >> 8); req[3] = (uint8_t)start;
    req[4] = (uint8_t)(count >> 8); req[5] = (uint8_t)count;
    uint16_t c = crc16(req, 6);
    req[6] = (uint8_t)c; req[7] = (uint8_t)(c >> 8);

    tcflush(fd, TCIFLUSH);
    if (write(fd, req, 8) != 8) { snprintf(err, errlen, "falha ao escrever na serial"); return -1; }
    tcdrain(fd);

    uint8_t rsp[256];
    int want = 5 + 2 * count;
    int got = read_exact(fd, rsp, 3, 1000);
    if (got < 3) { snprintf(err, errlen, "sem resposta (reg %d)", start); return -1; }
    if (rsp[0] != req[0]) { snprintf(err, errlen, "endereco errado na resposta"); return -1; }
    if (rsp[1] == 0x83) {
        read_exact(fd, rsp + 3, 2, 200);
        snprintf(err, errlen, "excecao Modbus %d (reg %d)", rsp[2], start);
        return -1;
    }
    if (rsp[1] != 0x03 || rsp[2] != 2 * count) { snprintf(err, errlen, "resposta inesperada (reg %d)", start); return -1; }
    got += read_exact(fd, rsp + 3, want - 3, 500);
    if (got < want) { snprintf(err, errlen, "resposta incompleta (reg %d)", start); return -1; }
    uint16_t rc = (uint16_t)(rsp[want - 2] | (rsp[want - 1] << 8));
    if (rc != crc16(rsp, want - 2)) { snprintf(err, errlen, "CRC invalido (reg %d)", start); return -1; }
    for (int i = 0; i < count; i++) out[i] = (uint16_t)((rsp[3 + 2 * i] << 8) | rsp[4 + 2 * i]);
    return 0;
}

static void *poll_thread(void *arg) {
    (void)arg;
    int fd = -1;
    while (running) {
        if (fd < 0) {
            fd = serial_open();
            if (fd < 0) {
                pthread_mutex_lock(&st_mx);
                st.online = 0; st.err_count++;
                snprintf(st.last_error, sizeof st.last_error, "nao abriu %s: %s", cfg_dev, strerror(errno));
                pthread_mutex_unlock(&st_mx);
                sleep(5);
                continue;
            }
        }
        uint16_t tmp[NREGS]; uint8_t ok[NREGS];
        memset(ok, 0, sizeof ok);
        int all_ok = 1; char err[96] = "";
        for (int b = 0; b < NBLOCKS && running; b++) {
            if (mb_read(fd, blocks[b].start, blocks[b].count, tmp + blocks[b].start, err, sizeof err) == 0) {
                for (int i = 0; i < blocks[b].count; i++) ok[blocks[b].start + i] = 1;
            } else {
                all_ok = 0;
            }
            usleep(50000); /* intervalo entre perguntas */
        }
        pthread_mutex_lock(&st_mx);
        for (int i = 0; i < NREGS; i++) if (ok[i]) { st.regs[i] = tmp[i]; st.valid[i] = 1; }
        if (ok[0] || ok[14]) {
            st.online = 1; st.ok_count++;
            st.last_ok = time(NULL);
            st.uptime_last_ok = (unsigned long)(time(NULL) - start_time);
        } else {
            st.online = 0;
        }
        if (!all_ok) { st.err_count++; snprintf(st.last_error, sizeof st.last_error, "%s", err); }
        else st.last_error[0] = 0;
        pthread_mutex_unlock(&st_mx);

        for (int t = 0; t < cfg_interval_ms && running; t += 100) usleep(100000);
    }
    if (fd >= 0) close(fd);
    return NULL;
}

/* ---------------- descricao dos dados ---------------- */
static const char *acao_bits[8] = {
    "Desligado", "Standby", "Succao", "AguardandoDescarga",
    "LimpezaFiltro", "AguardandoMotorParar", "AlarmeFiltroEntupido", "AlarmeFaltaMaterial"
};
static const char *io_bits[8] = {
    "EntradaFaltaMaterial", "EntradaFiltroEntupido", NULL, NULL,
    "SaidaSuccao", "SaidaValvulaSopro", "SaidaAlarme", NULL
};
typedef struct { int reg; const char *name; const char *unit; } Param;
static const Param params[] = {
    {3,  "TempoSuccao", "s"},
    {4,  "CicloLimpezaFiltro", "vezes"},
    {6,  "TempoFiltro", "s"},
    {7,  "TempoChecagemDescarga", "s"},
    {8,  "StandbyAposMotor", "s"},
    {9,  "LimpezaFiltroAposSuccao", "s"},
    {10, "EsperaCicloSuccao", "x10 s"},
    {17, "ProporcaoMistura", "%"},
    {24, "ContagemAlarmeFalta", "vezes"},
    {25, "ContagemParadaFalta", "vezes"},
    {29, "HorasMotor", "x10 h"},
    {31, "TempoDeteccaoFalta", "s"},
    {34, "AtrasoParadaMotor", "s"},
    {35, "TotalMisturas", ""},
    {36, "TotalLimpezas", ""},
    {37, "TotalAlarmesFalta", ""},
};
#define NPARAMS (int)(sizeof(params) / sizeof(params[0]))

static const char *estado_texto(uint16_t a) {
    if (a & 0x80) return "Alarme: falta de material";
    if (a & 0x40) return "Alarme: filtro entupido";
    if (a & 0x04) return "Succao";
    if (a & 0x10) return "Limpando filtro";
    if (a & 0x08) return "Aguardando descarga";
    if (a & 0x20) return "Aguardando motor parar";
    if (a & 0x02) return "Standby";
    if (a & 0x01) return "Desligado";
    return "Desconhecido";
}

/* ---------------- OPC-UA ---------------- */
static UA_UInt16 ns;

static void add_var(UA_Server *s, const UA_NodeId *parent, const char *id, const char *name,
                    const UA_DataType *type, const void *init, const char *desc) {
    UA_VariableAttributes a = UA_VariableAttributes_default;
    UA_Variant_setScalarCopy(&a.value, init, type);
    a.dataType = type->typeId;
    a.displayName = UA_LOCALIZEDTEXT("pt-BR", (char *)name);
    if (desc) a.description = UA_LOCALIZEDTEXT("pt-BR", (char *)desc);
    a.accessLevel = UA_ACCESSLEVELMASK_READ;      /* somente leitura */
    a.userAccessLevel = UA_ACCESSLEVELMASK_READ;
    UA_Server_addVariableNode(s, UA_NODEID_STRING(ns, (char *)id), *parent,
                              UA_NODEID_NUMERIC(0, UA_NS0ID_HASCOMPONENT),
                              UA_QUALIFIEDNAME(ns, (char *)name),
                              UA_NODEID_NUMERIC(0, UA_NS0ID_BASEDATAVARIABLETYPE), a, NULL, NULL);
    UA_Variant_clear(&a.value);
}

static UA_NodeId add_folder(UA_Server *s, const UA_NodeId *parent, const char *id, const char *name) {
    UA_ObjectAttributes a = UA_ObjectAttributes_default;
    a.displayName = UA_LOCALIZEDTEXT("pt-BR", (char *)name);
    UA_NodeId out;
    UA_Server_addObjectNode(s, UA_NODEID_STRING(ns, (char *)id), *parent,
                            UA_NODEID_NUMERIC(0, UA_NS0ID_ORGANIZES),
                            UA_QUALIFIEDNAME(ns, (char *)name),
                            UA_NODEID_NUMERIC(0, UA_NS0ID_FOLDERTYPE), a, NULL, &out);
    return out;
}

static void set_val(UA_Server *s, const char *id, const void *v, const UA_DataType *t) {
    UA_Variant var; UA_Variant_setScalar(&var, (void *)v, t);
    UA_Server_writeValue(s, UA_NODEID_STRING(ns, (char *)id), var);
}

static void build_nodes(UA_Server *s) {
    UA_NodeId objects = UA_NODEID_NUMERIC(0, UA_NS0ID_OBJECTSFOLDER);
    UA_NodeId root = add_folder(s, &objects, "Shini", "Shini");
    UA_NodeId fa = add_folder(s, &root, "Shini.Acao", "Acao");
    UA_NodeId fio = add_folder(s, &root, "Shini.IO", "IO");
    UA_NodeId fp = add_folder(s, &root, "Shini.Parametros", "Parametros");
    UA_NodeId fr = add_folder(s, &root, "Shini.Registradores", "Registradores");

    UA_Boolean b = false; UA_UInt16 u = 0; UA_UInt32 u32 = 0; UA_String str = UA_STRING("");
    add_var(s, &root, "Shini.Online", "Online", &UA_TYPES[UA_TYPES_BOOLEAN], &b, "Shini respondendo na RS485");
    add_var(s, &root, "Shini.Estado", "Estado", &UA_TYPES[UA_TYPES_STRING], &str, "Acao atual em texto");
    add_var(s, &root, "Shini.AcaoBruta", "AcaoBruta", &UA_TYPES[UA_TYPES_UINT16], &u, "Registrador 14");
    add_var(s, &root, "Shini.IOBruto", "IOBruto", &UA_TYPES[UA_TYPES_UINT16], &u, "Registrador 13");
    add_var(s, &root, "Shini.LeiturasOk", "LeiturasOk", &UA_TYPES[UA_TYPES_UINT32], &u32, NULL);
    add_var(s, &root, "Shini.Erros", "Erros", &UA_TYPES[UA_TYPES_UINT32], &u32, NULL);
    add_var(s, &root, "Shini.SegundosDesdeUltimaLeitura", "SegundosDesdeUltimaLeitura",
            &UA_TYPES[UA_TYPES_UINT32], &u32, NULL);

    char id[64];
    for (int i = 0; i < 8; i++) {
        snprintf(id, sizeof id, "Shini.Acao.%s", acao_bits[i]);
        add_var(s, &fa, id, acao_bits[i], &UA_TYPES[UA_TYPES_BOOLEAN], &b, NULL);
        if (io_bits[i]) {
            snprintf(id, sizeof id, "Shini.IO.%s", io_bits[i]);
            add_var(s, &fio, id, io_bits[i], &UA_TYPES[UA_TYPES_BOOLEAN], &b, NULL);
        }
    }
    for (int i = 0; i < NPARAMS; i++) {
        snprintf(id, sizeof id, "Shini.Parametros.%s", params[i].name);
        char d[48]; snprintf(d, sizeof d, "Registrador %d (%s)", params[i].reg, params[i].unit);
        add_var(s, &fp, id, params[i].name, &UA_TYPES[UA_TYPES_UINT16], &u, d);
    }
    for (int b2 = 0; b2 < NBLOCKS; b2++)
        for (int r = blocks[b2].start; r < blocks[b2].start + blocks[b2].count; r++) {
            char nm[16]; snprintf(nm, sizeof nm, "R%02d", r);
            snprintf(id, sizeof id, "Shini.Registradores.%s", nm);
            add_var(s, &fr, id, nm, &UA_TYPES[UA_TYPES_UINT16], &u, NULL);
        }
}

static void update_nodes(UA_Server *s) {
    State c;
    pthread_mutex_lock(&st_mx); c = st; pthread_mutex_unlock(&st_mx);

    UA_Boolean on = c.online ? true : false;
    set_val(s, "Shini.Online", &on, &UA_TYPES[UA_TYPES_BOOLEAN]);
    UA_String e = UA_STRING((char *)(c.online ? estado_texto(c.regs[14]) : "Sem comunicacao"));
    set_val(s, "Shini.Estado", &e, &UA_TYPES[UA_TYPES_STRING]);
    set_val(s, "Shini.AcaoBruta", &c.regs[14], &UA_TYPES[UA_TYPES_UINT16]);
    set_val(s, "Shini.IOBruto", &c.regs[13], &UA_TYPES[UA_TYPES_UINT16]);
    UA_UInt32 okc = (UA_UInt32)c.ok_count, erc = (UA_UInt32)c.err_count;
    set_val(s, "Shini.LeiturasOk", &okc, &UA_TYPES[UA_TYPES_UINT32]);
    set_val(s, "Shini.Erros", &erc, &UA_TYPES[UA_TYPES_UINT32]);
    UA_UInt32 age = c.ok_count ? (UA_UInt32)((unsigned long)(time(NULL) - start_time) - c.uptime_last_ok) : 0;
    set_val(s, "Shini.SegundosDesdeUltimaLeitura", &age, &UA_TYPES[UA_TYPES_UINT32]);

    char id[64];
    for (int i = 0; i < 8; i++) {
        UA_Boolean v = (c.regs[14] >> i) & 1;
        snprintf(id, sizeof id, "Shini.Acao.%s", acao_bits[i]);
        set_val(s, id, &v, &UA_TYPES[UA_TYPES_BOOLEAN]);
        if (io_bits[i]) {
            UA_Boolean w = (c.regs[13] >> i) & 1;
            snprintf(id, sizeof id, "Shini.IO.%s", io_bits[i]);
            set_val(s, id, &w, &UA_TYPES[UA_TYPES_BOOLEAN]);
        }
    }
    for (int i = 0; i < NPARAMS; i++) {
        snprintf(id, sizeof id, "Shini.Parametros.%s", params[i].name);
        set_val(s, id, &c.regs[params[i].reg], &UA_TYPES[UA_TYPES_UINT16]);
    }
    for (int b = 0; b < NBLOCKS; b++)
        for (int r = blocks[b].start; r < blocks[b].start + blocks[b].count; r++) {
            snprintf(id, sizeof id, "Shini.Registradores.R%02d", r);
            set_val(s, id, &c.regs[r], &UA_TYPES[UA_TYPES_UINT16]);
        }
}

/* Controle de acesso: ninguem altera nada pelo OPC-UA (so leitura e navegacao) */
static UA_Boolean deny_add_node(UA_Server *s, UA_AccessControl *ac, const UA_NodeId *sid, void *sc,
                                const UA_AddNodesItem *i) { (void)s;(void)ac;(void)sid;(void)sc;(void)i; return false; }
static UA_Boolean deny_add_ref(UA_Server *s, UA_AccessControl *ac, const UA_NodeId *sid, void *sc,
                               const UA_AddReferencesItem *i) { (void)s;(void)ac;(void)sid;(void)sc;(void)i; return false; }
static UA_Boolean deny_del_node(UA_Server *s, UA_AccessControl *ac, const UA_NodeId *sid, void *sc,
                                const UA_DeleteNodesItem *i) { (void)s;(void)ac;(void)sid;(void)sc;(void)i; return false; }
static UA_Boolean deny_del_ref(UA_Server *s, UA_AccessControl *ac, const UA_NodeId *sid, void *sc,
                               const UA_DeleteReferencesItem *i) { (void)s;(void)ac;(void)sid;(void)sc;(void)i; return false; }
static UA_UInt32 rights_none(UA_Server *s, UA_AccessControl *ac, const UA_NodeId *sid, void *sc,
                             const UA_NodeId *nid, void *nc) { (void)s;(void)ac;(void)sid;(void)sc;(void)nid;(void)nc; return 0; }
static UA_Byte level_read(UA_Server *s, UA_AccessControl *ac, const UA_NodeId *sid, void *sc,
                          const UA_NodeId *nid, void *nc) { (void)s;(void)ac;(void)sid;(void)sc;(void)nid;(void)nc; return UA_ACCESSLEVELMASK_READ; }
static UA_Boolean exec_no(UA_Server *s, UA_AccessControl *ac, const UA_NodeId *sid, void *sc,
                          const UA_NodeId *mid, void *mc) { (void)s;(void)ac;(void)sid;(void)sc;(void)mid;(void)mc; return false; }
static UA_Boolean exec_obj_no(UA_Server *s, UA_AccessControl *ac, const UA_NodeId *sid, void *sc,
                              const UA_NodeId *mid, void *mc, const UA_NodeId *oid, void *oc) {
    (void)s;(void)ac;(void)sid;(void)sc;(void)mid;(void)mc;(void)oid;(void)oc; return false; }

static void lock_down(UA_ServerConfig *c) {
    c->accessControl.allowAddNode = deny_add_node;
    c->accessControl.allowAddReference = deny_add_ref;
    c->accessControl.allowDeleteNode = deny_del_node;
    c->accessControl.allowDeleteReference = deny_del_ref;
    c->accessControl.getUserRightsMask = rights_none;
    c->accessControl.getUserAccessLevel = level_read;
    c->accessControl.getUserExecutable = exec_no;
    c->accessControl.getUserExecutableOnObject = exec_obj_no;
}

/* ---------------- pagina web (somente GET) ---------------- */
static const char *PAGE =
"<!DOCTYPE html><html lang=pt-BR><head><meta charset=utf-8>"
"<meta name=viewport content='width=device-width,initial-scale=1'>"
"<title>Shini SAL-810G - ao vivo</title><style>"
"body{font:14px/1.4 system-ui,sans-serif;margin:0;background:#f4f5f7;color:#1d2330}"
"header{background:#1d2330;color:#fff;padding:14px 20px;display:flex;gap:12px;align-items:center;flex-wrap:wrap}"
"header h1{font-size:17px;margin:0;font-weight:600}"
".badge{padding:3px 10px;border-radius:12px;font-size:12px;font-weight:600}"
".on{background:#1f9d55;color:#fff}.off{background:#c53030;color:#fff}"
"main{padding:16px 20px;display:grid;gap:16px;grid-template-columns:repeat(auto-fit,minmax(280px,1fr))}"
"section{background:#fff;border:1px solid #dde1e7;border-radius:8px;padding:14px 16px}"
"h2{font-size:13px;text-transform:uppercase;letter-spacing:.04em;color:#5a6474;margin:0 0 10px}"
".big{font-size:22px;font-weight:600}"
"table{width:100%;border-collapse:collapse}td{padding:4px 0;border-bottom:1px solid #eef0f3}"
"td:last-child{text-align:right;font-variant-numeric:tabular-nums}"
".dot{display:inline-block;width:10px;height:10px;border-radius:50%;background:#cbd2d9;margin-right:8px}"
".dot.a{background:#1f9d55}.dot.al{background:#c53030}"
".muted{color:#5a6474;font-size:12px}"
".grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(64px,1fr));gap:6px}"
".reg{border:1px solid #eef0f3;border-radius:6px;padding:4px 6px;text-align:center}"
".reg b{display:block;font-size:15px}.flash{background:#fff6d6}"
"</style></head><body>"
"<header><h1>Shini SAL-810G &middot; leitura ao vivo</h1><span id=on class='badge off'>...</span>"
"<span class=muted style='color:#aab3c0' id=meta></span></header><main>"
"<section><h2>Estado</h2><div class=big id=estado>-</div>"
"<p class=muted id=idade></p></section>"
"<section><h2>Acao atual (reg. 14)</h2><table id=acao></table></section>"
"<section><h2>Entradas e saidas (reg. 13)</h2><table id=io></table></section>"
"<section><h2>Parametros e contadores</h2><table id=par></table></section>"
"<section style='grid-column:1/-1'><h2>Registradores brutos</h2><div class=grid id=regs></div>"
"<p class=muted>Somente leitura. Esta pagina nao envia nenhum comando ao Shini.</p></section>"
"</main><script>"
"const prev={};"
"function rows(el,list){document.getElementById(el).innerHTML=list.map(r=>'<tr><td>'+r[0]+'</td><td>'+r[1]+'</td></tr>').join('')}"
"function dot(v,alarm){return '<span class=\"dot '+(v?(alarm?'al':'a'):'')+'\"></span>'+(v?'sim':'nao')}"
"async function tick(){try{const r=await fetch('data.json',{cache:'no-store'});const d=await r.json();"
"const on=document.getElementById('on');on.textContent=d.online?'ONLINE':'SEM COMUNICACAO';on.className='badge '+(d.online?'on':'off');"
"document.getElementById('estado').textContent=d.estado;"
"document.getElementById('idade').textContent='Ultima leitura ha '+d.idade_s+' s · leituras ok: '+d.ok+' · erros: '+d.erros+(d.ultimo_erro?' · ultimo erro: '+d.ultimo_erro:'');"
"document.getElementById('meta').textContent=d.dev+' · '+d.baud+' bps · escravo '+d.escravo;"
"rows('acao',d.acao.map(a=>[a.nome,dot(a.v,a.nome.startsWith('Alarme'))]));"
"rows('io',d.io.map(a=>[a.nome,dot(a.v,a.nome=='SaidaAlarme')]));"
"rows('par',d.par.map(p=>[p.nome+' <span class=muted>(R'+p.reg+(p.un?', '+p.un:'')+')</span>',p.v]));"
"document.getElementById('regs').innerHTML=d.regs.map(x=>{const ch=prev[x[0]]!==undefined&&prev[x[0]]!==x[1];prev[x[0]]=x[1];"
"return '<div class=\"reg'+(ch?' flash':'')+'\"><span class=muted>R'+x[0]+'</span><b>'+x[1]+'</b></div>'}).join('');"
"}catch(e){const on=document.getElementById('on');on.textContent='GATEWAY SEM RESPOSTA';on.className='badge off'}}"
"tick();setInterval(tick,1000);"
"</script></body></html>";

static int build_json(char *o, size_t n) {
    State c;
    pthread_mutex_lock(&st_mx); c = st; pthread_mutex_unlock(&st_mx);
    unsigned long age = c.ok_count ? (unsigned long)(time(NULL) - start_time) - c.uptime_last_ok : 0;
    char err[200]; int k = 0;
    for (const char *p = c.last_error; *p && k < 190; p++) if (*p != '"' && *p != '\\') err[k++] = *p;
    err[k] = 0;
    size_t L = 0;
#define A(...) L += (size_t)snprintf(o + L, L < n ? n - L : 0, __VA_ARGS__)
    A("{\"online\":%s,\"estado\":\"%s\",\"idade_s\":%lu,\"ok\":%lu,\"erros\":%lu,\"ultimo_erro\":\"%s\","
      "\"dev\":\"%s\",\"baud\":%d,\"escravo\":%d,\"acao\":[",
      c.online ? "true" : "false", c.online ? estado_texto(c.regs[14]) : "Sem comunicacao",
      age, c.ok_count, c.err_count, err, cfg_dev, cfg_baud, cfg_slave);
    for (int i = 0; i < 8; i++) A("%s{\"nome\":\"%s\",\"v\":%d}", i ? "," : "", acao_bits[i], (c.regs[14] >> i) & 1);
    A("],\"io\":[");
    int f = 0;
    for (int i = 0; i < 8; i++) if (io_bits[i]) A("%s{\"nome\":\"%s\",\"v\":%d}", f++ ? "," : "", io_bits[i], (c.regs[13] >> i) & 1);
    A("],\"par\":[");
    for (int i = 0; i < NPARAMS; i++)
        A("%s{\"nome\":\"%s\",\"reg\":%d,\"un\":\"%s\",\"v\":%u}", i ? "," : "", params[i].name, params[i].reg,
          params[i].unit, c.regs[params[i].reg]);
    A("],\"regs\":[");
    f = 0;
    for (int b = 0; b < NBLOCKS; b++)
        for (int r = blocks[b].start; r < blocks[b].start + blocks[b].count; r++)
            A("%s[%d,%u]", f++ ? "," : "", r, c.regs[r]);
    A("]}");
#undef A
    return (int)(L < n ? L : n - 1);
}

static void send_all(int fd, const char *p, size_t n) {
    while (n) { ssize_t w = send(fd, p, n, MSG_NOSIGNAL); if (w <= 0) return; p += w; n -= (size_t)w; }
}

static void *http_thread(void *arg) {
    (void)arg;
    int s = socket(AF_INET, SOCK_STREAM, 0);
    int one = 1; setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    struct sockaddr_in a; memset(&a, 0, sizeof a);
    a.sin_family = AF_INET; a.sin_port = htons((uint16_t)cfg_http_port); a.sin_addr.s_addr = INADDR_ANY;
    if (bind(s, (struct sockaddr *)&a, sizeof a) < 0 || listen(s, 8) < 0) {
        fprintf(stderr, "web: nao abriu porta %d: %s\n", cfg_http_port, strerror(errno));
        return NULL;
    }
    static char body[16384];
    while (running) {
        fd_set rf; FD_ZERO(&rf); FD_SET(s, &rf);
        struct timeval tv = {1, 0};
        if (select(s + 1, &rf, NULL, NULL, &tv) <= 0) continue;
        int c = accept(s, NULL, NULL);
        if (c < 0) continue;
        struct timeval to = {2, 0};
        setsockopt(c, SOL_SOCKET, SO_RCVTIMEO, &to, sizeof to);
        char req[1024]; ssize_t n = recv(c, req, sizeof req - 1, 0);
        if (n <= 0) { close(c); continue; }
        req[n] = 0;
        const char *ctype = "text/html; charset=utf-8"; const char *bp; int blen; int code = 200;
        if (strncmp(req, "GET ", 4) != 0) {
            code = 405; bp = "somente GET"; blen = (int)strlen(bp); ctype = "text/plain";
        } else if (strncmp(req + 4, "/data.json", 10) == 0) {
            blen = build_json(body, sizeof body); bp = body; ctype = "application/json";
        } else {
            bp = PAGE; blen = (int)strlen(PAGE);
        }
        char hdr[256];
        int hl = snprintf(hdr, sizeof hdr,
                          "HTTP/1.1 %d %s\r\nContent-Type: %s\r\nContent-Length: %d\r\n"
                          "Cache-Control: no-store\r\nConnection: close\r\n\r\n",
                          code, code == 200 ? "OK" : "Method Not Allowed", ctype, blen);
        send_all(c, hdr, (size_t)hl);
        send_all(c, bp, (size_t)blen);
        close(c);
    }
    close(s);
    return NULL;
}

/* ---------------- main ---------------- */
int main(int argc, char **argv) {
    int opt;
    while ((opt = getopt(argc, argv, "d:b:s:o:w:i:h")) != -1) {
        switch (opt) {
        case 'd': cfg_dev = optarg; break;
        case 'b': cfg_baud = atoi(optarg); break;
        case 's': cfg_slave = atoi(optarg); break;
        case 'o': cfg_opc_port = atoi(optarg); break;
        case 'w': cfg_http_port = atoi(optarg); break;
        case 'i': cfg_interval_ms = atoi(optarg); break;
        default:
            fprintf(stderr, "uso: %s [-d /dev/ttyS4] [-b 9600] [-s 1] [-o 4841] [-w 8081] [-i 2000]\n", argv[0]);
            return 1;
        }
    }
    if (cfg_interval_ms < 500) cfg_interval_ms = 500;
    signal(SIGINT, stop_handler);
    signal(SIGTERM, stop_handler);
    signal(SIGPIPE, SIG_IGN);
    start_time = time(NULL);
    snprintf(st.last_error, sizeof st.last_error, "aguardando primeira leitura");

    pthread_t tp, th;
    pthread_create(&tp, NULL, poll_thread, NULL);
    pthread_create(&th, NULL, http_thread, NULL);

    UA_Server *server = UA_Server_new();
    UA_ServerConfig *cfg = UA_Server_getConfig(server);
    UA_ServerConfig_setMinimal(cfg, (UA_UInt16)cfg_opc_port, NULL);
    UA_LocalizedText_clear(&cfg->applicationDescription.applicationName);
    cfg->applicationDescription.applicationName = UA_LOCALIZEDTEXT_ALLOC("pt-BR", "Shini SAL-810G Gateway");
    ns = UA_Server_addNamespace(server, "urn:chenhsong:shini");
    build_nodes(server);

    lock_down(cfg); /* depois de criar os nos: o proprio programa precisou cria-los */
    if (UA_Server_run_startup(server) != UA_STATUSCODE_GOOD) {
        fprintf(stderr, "OPC-UA: falha ao iniciar na porta %d\n", cfg_opc_port);
        running = false;
    }
    printf("shini_gw: serial %s %d bps escravo %d | OPC-UA opc.tcp://0.0.0.0:%d | web http://0.0.0.0:%d\n",
           cfg_dev, cfg_baud, cfg_slave, cfg_opc_port, cfg_http_port);
    fflush(stdout);

    struct timeval last = {0, 0};
    while (running) {
        UA_Server_run_iterate(server, true);
        struct timeval now; gettimeofday(&now, NULL);
        long ms = (now.tv_sec - last.tv_sec) * 1000L + (now.tv_usec - last.tv_usec) / 1000L;
        if (ms >= 500) { update_nodes(server); last = now; }
    }
    UA_Server_run_shutdown(server);
    UA_Server_delete(server);
    pthread_join(tp, NULL);
    pthread_join(th, NULL);
    return 0;
}
