/* CPPlugin: thin NOR-flash shim for wired/wireless CarPlay on BMW CIC HIGH (QNX 6.3.2, SH4).
 *
 * Lives on /mnt/EFS_RO/Hmi/data/ro/Plugins/CPL/CPPlugin.so so HmiMain always finds and
 * loads the plugin at boot regardless of HDD spin-up timing. Keeps only HmiMain's C++
 * PluginApp / Parcel / KeyMap glue, early-boot hooks (HMI ProcUnit capture, nosvs.on),
 * and a single dlopen/dlsym of cicplay_hmi_bind() from /mnt/hbdebug/cpl/libcicplay.so.
 *
 * All heavy HMI logic (IBA build profiles, display/audio/voice/L1 state machine,
 * key/PTT/Tel/TUI/GPS hooks and SH4 scanners, HSCT resolver, camera guard, auto-open
 * loop) lives in src/plugin/cpl_hmi.cpp inside libcicplay.so on HDD. */
namespace bmw {
class IDispatcher;
class Bundle;
class Parcel;
class Variant { public: unsigned int type() const; };
template <class K, class V> class Map {
public:
    void* getAssocAt(const K&, unsigned int&) const;
};
template <class T> class BasicString {
public:
    explicit BasicString(const T*);
    BasicString(const BasicString&);
    ~BasicString();
    const T* c_str() const;
    unsigned int length() const;
private:
    T* data;
};
/* Verified layout (AAPlugin): operator() == stub(object, parcel). object != 0. */
template <class R, class A1, class A2, class A3, class A4> class Delegate {
public:
    void* object;
    R (*stub)(void*, A1);
};
class PluginApp {
public:
    void updateModel(unsigned, int);
    PluginApp(IDispatcher&, BasicString<char>, const Bundle& dependencies, const Bundle& parameters);
    void addHandler(unsigned, const Delegate<bool, const Parcel&, void, void, void>&);
    void addHandler(unsigned, unsigned, const Delegate<bool, const Parcel&, void, void, void>&);
    /* addHandlerWithMap is not linked: older libAppFramework builds lack it (key_handlers()). */
    void updateModel(unsigned, const char*);
    void triggerEvent(unsigned);
private:
    unsigned int reserved[128];   /* deliberately oversized (native layout >= 268 B) */
};
}

#include "cpl_messages.h"
#ifndef CPL_HMI_HOST_TEST
#define CPL_I18N_SHIM_ONLY   /* only the button labels and the idle status here (NOR flash); libcicplay has the rest */
#endif
#include "cpl_i18n.h"
#include "cpl_paths.h"
#include "cpl_hmi_api.h"
#include "dark_mode.h"

/* QNX 6.3 libc (no C++ runtime headers available for this target). */
extern "C" {
int open(const char*, int, ...);
int write(int, const void*, unsigned int);
int close(int);
int read(int, void*, unsigned int);
int fsync(int);
int unlink(const char*);
int rename(const char*, const char*);
int mkdir(const char*, int);
int access(const char*, int);
struct timespec { long tv_sec; long tv_nsec; };
int clock_gettime(int, struct timespec*);
int nanosleep(const struct timespec*, struct timespec*);
unsigned int sleep(unsigned int);
int pthread_create(int*, const void*, void* (*)(void*), void*);
int pthread_detach(int);
int pthread_join(int, void**);
int pthread_self(void);
int pthread_mutex_init(void*, const void*);
int pthread_mutex_lock(void*);
int pthread_mutex_unlock(void*);
void* dlopen(const char*, int);
void* dlsym(void*, const char*);
int spawnl(int, const char*, const char*, ...);
int waitpid(int, int*, int);
int kill(int, int);
int shm_open(const char*, int, ...);
void* mmap(void*, unsigned int, int, int, int, long);
int munmap(void*, unsigned int);
int devctl(int, int, void*, unsigned int, int*);   /* <devctl.h>: returns 0 (EOK) or an errno value */
int* __get_errno_ptr(void);
}
#define errno (*__get_errno_ptr())
#define ESRCH 3
#define ECHILD 10
#define EINTR 4
#define P_NOWAIT 1
#define WNOHANG 0x0040
#define O_WRONLY 0x0001
#define O_APPEND 0x0008
#define O_CREAT  0x0100
#define O_TRUNC  0x0200

typedef char pointer_must_be_32_bits[sizeof(void*) == 4 ? 1 : -1];
typedef bmw::Delegate<bool, const bmw::Parcel&, void, void, void> Handler;
typedef char delegate_must_be_two_words[sizeof(Handler) == 8 ? 1 : -1];

namespace {

/* IDs must match CPPlugin.xml. */
enum {
    ACTION_BACK_MAIN = 303,
    ACTION_CONNECT = 381, ACTION_DISCONNECT = 387,
    ACTION_PHONES = 610, ACTION_PHONE_LIST = 611,   /* the list's: a row pressed */
    ACTION_PHONE_ADD = 617, ACTION_PHONE_CONNECT = 618, ACTION_PHONE_MAIN = 619, ACTION_PHONE_REMOVE = 620,
    ACTION_PHONE_DEL_YES = 638, ACTION_PHONE_DEL_NO = 644,
    PAGE_PHONES = 40, PAGE_PHONES_FIRST = 41, PAGE_PHONE = 50, PAGE_PHONE_FIRST = 51,
    PAGE_PHONE_DEL = 60, PAGE_PHONE_DEL_FIRST = 61,
    /* libcicplay's cpl_hmi.cpp fills them */
    MODEL_PHONE_LIST = 621,
    MODEL_PHONE_CONNECT = 628, MODEL_PHONE_MAIN = 629 /* raBoolModel */, MODEL_PHONE_REMOVE = 630,
    MODEL_PHONE_MAIN_TEXT = 636, MODEL_PHONE_DEL_LINE = 637, MODEL_PHONE_DEL_YES = 639, MODEL_PHONE_DEL_NO = 641,
    EVENT_PHONES = 634, EVENT_PHONE = 635, EVENT_PHONE_DEL = 642,
    /* "Add a phone": the steps before the code (an Info label), Next */
    ACTION_ADD_NEXT = 660, PAGE_ADD = 80, PAGE_ADD_FIRST = 81, PAGE_ADD_NEXT = 82,
    MODEL_ADD_TEXT = 661, MODEL_ADD_NEXT = 662, EVENT_ADD = 664, MODEL_PHONE_TITLE = 666,
    /* Bluetooth pairing: the code to compare with the iPhone's, Yes / No */
    ACTION_PAIR_YES = 650, ACTION_PAIR_NO = 651, PAGE_PAIR = 70, PAGE_PAIR_FIRST = 71, PAGE_PAIR_CODE = 72,
    PAGE_PAIR_YES = 74,
    MODEL_PAIR_TEXT = 653 /* an Info label */, MODEL_PAIR_CODE = 654, MODEL_PAIR_YES = 656, MODEL_PAIR_NO = 657,
    EVENT_PAIR = 658,
    /* "Dark mode" page (Settings' Dark mode row opens it): libcicplay fills it, saves the choice and opens it */
    ACTION_DARK_FIRST = 391,   /* 391..394: the radio buttons, the modes of dark_mode.h in order */
    PAGE_DARK = 30, PAGE_DARK_FIRST = 31,
    MODEL_STATUS = 382,
    MODEL_GAP = 386,         /* the blank line between the buttons and the status */
    MODEL_BTN_FIRST = 440,   /* 440..442: button labels, in CPL_W_BTN_* order */
    ACTION_SET_FIRST = 520, ACTION_SET_ROWS = 3,   /* 520..522: Settings and its rows (cicplay_hmi_settings 0..2) */
    ACTION_SET_MORE = 525, ACTION_SET_COUNT = 5,   /* 525 Dark mode, 526 CIC messages: cicplay_hmi_settings 3, 4 */
    PAGE_MAIN = 20, PAGE_MAIN_FIRST = 21,
    CP_SCREEN = 410, CP_KEYS = 411,
    CP_EVENT_VISIBLE = 11, CP_PARAM_VISIBLE = 23,
    TUI_EVENT_VIDEOCHANNEL = 6,
    EVENT_OPEN_CP = 402, EVENT_MAIN = 406,
    DATA_LOCATION = 430, DATA_LANGUAGE = 431
};

#ifdef CPL_HMI_HOST_TEST
/* Host unit test of the display state machine: include the real HMI runtime
 * in the same translation unit so all scenarios can inspect internal state while
 * still exercising the cpl_hmi_host / cpl_hmi_ops C ABI boundary. */
#include "cpl_hmi.cpp"
#endif
#include "ptt_stock.h"
#include "cpl_auto_mark.h"

/* ---------------- minimal shim helpers (NOR flash) ---------------- */
static unsigned int sh_put_int(char* buf, unsigned int pos, int v) {
    char tmp[12]; unsigned int n = 0;
    unsigned int u = v < 0 ? (unsigned int)(-v) : (unsigned int)v;
    if (v < 0) buf[pos++] = '-';
    do { tmp[n++] = (char)('0' + u % 10); u /= 10; } while (u);
    while (n) buf[pos++] = tmp[--n];
    return pos;
}
static unsigned int sh_put_str(char* buf, unsigned int pos, const char* s) {
    while (*s) buf[pos++] = *s++;
    return pos;
}
static long sh_mono_ms() {
    struct timespec t; clock_gettime(2 /* CLOCK_MONOTONIC */, &t);
    return t.tv_sec * 1000L + t.tv_nsec / 1000000L;
}
static int sh_file_exists(const char* p) { return access(p, 0) == 0; }
static int sh_touch(const char* p, int sync) {
    int f = open(p, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (f < 0) return 0;
    if (sync) { write(f, "1\n", 2); fsync(f); }
    close(f); return 1;
}

static volatile int sh_logs = 0;   /* its own flag in the host test too: libcicplay's g_logs is the page's view of it */
static int sh_clog(const char* s) {
    if (!sh_logs) return 1;
    int f = open(CPL_LOGDIR "/plugin.log", O_WRONLY | O_CREAT | O_APPEND, 0644);
    if (f < 0) return 1;
    char t[24]; unsigned k = sh_put_int(t, 0, (int)sh_mono_ms()); t[k++] = ' '; write(f, t, k);
    unsigned n = 0; while (s[n]) ++n;
    write(f, s, n); write(f, "\n", 1); close(f);
    return 1;
}
static void sh_clog_val(const char* tag, int value) {
    if (!sh_logs) return;
    char b[112]; unsigned n = sh_put_str(b, 0, tag); n = sh_put_str(b, n, "="); n = sh_put_int(b, n, value); b[n] = 0; sh_clog(b);
}

/* ---------------- UI & PluginApp bridge ---------------- */
static bmw::PluginApp* sh_app = 0;
static unsigned long sh_ui_mtx[16];
static volatile int sh_ui_ready = 0;
static int sh_hmi_tid = -1;
static void* sh_hmi_pu = 0;
static unsigned long sh_hmi_pu_fn = 0;
static volatile int sh_menu_loaded = 0;   /* PluginApp::start() + activate() succeeded */

struct ShUiGuard {
    int locked;
    ShUiGuard() : locked(0) { if (sh_ui_ready && pthread_self() != sh_hmi_tid) { pthread_mutex_lock(sh_ui_mtx); locked = 1; } }
    ~ShUiGuard() { if (locked) pthread_mutex_unlock(sh_ui_mtx); }
};
/* ---------------- page texts: UTF-8 in, UTF-16 out ---------------- */
/* Translated texts are UTF-8 (cpl_i18n.h), but updateModel(unsigned, const char*) shows each byte as one Latin-1
 * character. So texts go out through updateModel(unsigned, const BasicString<unsigned short>&); it and the string's
 * constructor and destructor are HmiMain exports, found with dlsym (sh_wide_init). If one is missing (sh_wide_ok 0),
 * texts go out as Latin-1, with the letters it lacks (Polish) written without their accents (sh_latin). */
typedef void (*WideCtor)(void* self, const unsigned short* text);
typedef void (*WideDtor)(void* self);
typedef void (*WideUpdate)(bmw::PluginApp* app, unsigned model, const void* text);
static WideCtor sh_wide_ctor = 0;
static WideDtor sh_wide_dtor = 0;
static WideUpdate sh_wide_update = 0;
static int sh_wide_ok = 0;
/* updateModel(unsigned, bool), also by dlsym: the tick of a checkbox (its raBoolModel). */
typedef void (*TickUpdate)(bmw::PluginApp* app, unsigned model, bool on);
static TickUpdate sh_tick_update = 0;
static void sh_wide_init(void* self) {
    sh_wide_ctor = (WideCtor)dlsym(self, "_ZN3bmw11BasicStringItEC1EPKt");
    sh_wide_dtor = (WideDtor)dlsym(self, "_ZN3bmw11BasicStringItED1Ev");
    sh_wide_update = (WideUpdate)dlsym(self, "_ZN3bmw9PluginApp11updateModelEjRKNS_11BasicStringItEE");
    sh_wide_ok = sh_wide_ctor && sh_wide_dtor && sh_wide_update;
    sh_tick_update = (TickUpdate)dlsym(self, "_ZN3bmw9PluginApp11updateModelEjb");
}
/* UTF-8 -> UTF-16 units (2- and 3-byte sequences; nothing of ours is outside the BMP). A byte that does not start a
 * complete sequence is taken as the Latin-1 character it is. */
static void sh_widen(const char* text, unsigned short* out, unsigned cap) {
    const unsigned char* s = reinterpret_cast<const unsigned char*>(text);
    unsigned n = 0;
    while (*s && n + 1 < cap) {
        unsigned c = *s++;
        unsigned tail = (c & 0xe0u) == 0xc0u ? 1 : (c & 0xf0u) == 0xe0u ? 2 : 0;
        unsigned v = c & (0x3fu >> tail), k = 0;
        while (k < tail && (s[k] & 0xc0u) == 0x80u) v = (v << 6) | (s[k++] & 0x3fu);
        if (tail && k == tail) { c = v; s += tail; }
        out[n++] = (unsigned short)c;
    }
    out[n] = 0;
}
/* One UTF-16 unit as Latin-1; Polish letters lose their accent. */
static char sh_latin(unsigned short c) {
    static const unsigned short kFrom[16] = {0x104, 0x105, 0x106, 0x107, 0x118, 0x119, 0x141, 0x142, 0x143, 0x144,
                                             0x15a, 0x15b, 0x179, 0x17a, 0x17b, 0x17c};
    static const char kTo[] = "AaCcEeLlNnSsZzZz";
    if (c < 0x100) return (char)c;
    for (int i = 0; i < 16; ++i)
        if (c == kFrom[i]) return kTo[i];
    return '?';
}
static void sh_ui(void* a, unsigned m, const char* v) {
    if (!a || !sh_menu_loaded) return;
    bmw::PluginApp* app = static_cast<bmw::PluginApp*>(a);
    if (!v) v = "";
    unsigned short w[400];
    int wide = sh_wide_ok;
    sh_widen(v, w, sizeof w / sizeof w[0]);
    if (!wide) {
        char b[sizeof w / sizeof w[0]];
        unsigned n = 0;
        do b[n] = sh_latin(w[n]); while (w[n++]);
        ShUiGuard g;
        app->updateModel(m, b);
        return;
    }
    union { void* p; unsigned long margin[4]; } str;   /* the string object is one pointer; the rest is margin */
    ShUiGuard g;                                        /* made, sent and freed under the same lock */
    sh_wide_ctor(&str, w);
    sh_wide_update(app, m, &str);
    sh_wide_dtor(&str);
}
static int sh_tick(void* a, unsigned m, int on) {
    if (!a || !sh_tick_update || !sh_menu_loaded) return 0;   /* as sh_ui: no model before the menu is loaded */
    ShUiGuard g;
    sh_tick_update(static_cast<bmw::PluginApp*>(a), m, on != 0);
    return 1;
}

/* ---------------- lists and tick boxes ---------------- */
/* A list's rows go out as a DataTableBase over a Map<unsigned, Variant>: cell (row, column) at key row * columns + column,
 * each Variant a pointer to a Variant::ObjectContainer<BasicString<unsigned short>> = {vptr, string}. All HmiMain
 * exports, found with dlsym (sh_list_init). Two maps in turn: the one sent last is left alone until the next is sent.
 * If one is missing nothing is sent, and the log says so once. */
typedef void (*MapCtor)(void* self, int buckets);
typedef void** (*MapAt)(void* self, const unsigned* key);
typedef void (*MapClear)(void* self);
typedef void (*TableCtor)(void* self, void* map, unsigned columns);
typedef void (*TableUpdate)(bmw::PluginApp* app, unsigned model, const void* table);
typedef void (*BoolUpdate)(bmw::PluginApp* app, unsigned model, bool on);
static struct {
    MapCtor map; MapAt at; MapClear clear; TableCtor table; TableUpdate send; BoolUpdate flag;
    const unsigned long* text_vt;
    unsigned long maps[2][16], tables[2][8];   /* 24 and 14 bytes on the CIC: the rest is margin */
    int made[2], last;
} sh_list;
static void sh_list_init(void* self) {
    sh_list.map = (MapCtor)dlsym(self, "_ZN3bmw3MapIjNS_7VariantEEC1Ei");
    sh_list.at = (MapAt)dlsym(self, "_ZN3bmw3MapIjNS_7VariantEEixERKj");
    sh_list.clear = (MapClear)dlsym(self, "_ZN3bmw3MapIjNS_7VariantEE9removeAllEv");
    sh_list.table = (TableCtor)dlsym(self, "_ZN3bmw13DataTableBaseC1EPNS_3MapIjNS_7VariantEEEj");
    if (!sh_list.table) sh_list.table = (TableCtor)dlsym(self, "_ZN3bmw13DataTableBaseC2EPNS_3MapIjNS_7VariantEEEj");
    sh_list.send = (TableUpdate)dlsym(self, "_ZN3bmw9PluginApp11updateModelEjRKNS_13DataTableBaseE");
    sh_list.flag = (BoolUpdate)dlsym(self, "_ZN3bmw9PluginApp11updateModelEjb");
    sh_list.text_vt = (const unsigned long*)dlsym(self, "_ZTVN3bmw7Variant15ObjectContainerINS_11BasicStringItEEEE");
}
static void sh_rows(void* a, unsigned m, const char* const* rows, int n) {
    static int told = 0;
    if (!a || !sh_menu_loaded || n < 1) return;
    if (!(sh_list.map && sh_list.at && sh_list.clear && sh_list.table && sh_list.send && sh_list.text_vt && sh_wide_ok)) {
        if (!told) { told = 1; sh_clog("list: HmiMain lacks an export for lists, the list stays empty"); }
        return;
    }
    ShUiGuard g;
    int b = !sh_list.last;
    void* map = sh_list.maps[b];
    if (!sh_list.made[b]) { sh_list.map(map, 10); sh_list.made[b] = 1; }
    else sh_list.clear(map);   /* deletes the rows' containers and texts */
    for (int r = 0; r < n; ++r) {
        unsigned short w[128];
        unsigned key = (unsigned)r;
        unsigned long* cell = static_cast<unsigned long*>(::operator new(2 * sizeof(unsigned long)));
        if (!cell) return;
        sh_widen(rows[r] ? rows[r] : "", w, sizeof w / sizeof w[0]);
        cell[0] = (unsigned long)(sh_list.text_vt + 2);   /* past offset-to-top and typeinfo */
        sh_wide_ctor(&cell[1], w);
        *sh_list.at(map, &key) = cell;
    }
    sh_list.table(sh_list.tables[b], map, 1);
    sh_list.send(static_cast<bmw::PluginApp*>(a), m, sh_list.tables[b]);
    sh_list.last = b;
}
static void sh_bool(void* a, unsigned m, int on) {
    if (!a || !sh_menu_loaded || !sh_list.flag) return;
    ShUiGuard g;
    sh_list.flag(static_cast<bmw::PluginApp*>(a), m, on != 0);
}

/* ---------------- page language (cpl_i18n.h) ---------------- */
static volatile int sh_lang = CPL_LANG_EN;   /* column, from sh_cic_lang */
static volatile int sh_cic_lang = 0;         /* the CIC's language number, 0 until one is read */
static void sh_buttons(void* a) {
    for (int i = 0; i < 3; ++i) {   /* CPL_W_BTN_CONNECT.. in model order */
        char b[64];
        b[cpl_word_put(b, 0, sizeof b, CPL_W_BTN_CONNECT + i, sh_lang)] = 0;
        sh_ui(a, MODEL_BTN_FIRST + i, b);
    }
    sh_ui(a, MODEL_GAP, " ");
}
static void sh_trigger_event(void* a, unsigned e) {
    if (a && sh_menu_loaded) static_cast<bmw::PluginApp*>(a)->triggerEvent(e);
}
static int sh_spawn(void* (*fn)(void*)) {
    int tid = 0; int rc = pthread_create(&tid, 0, fn, 0);
    if (rc == 0) pthread_detach(tid);
    return rc;
}
static void sh_add(bmw::PluginApp* app, unsigned id, bool (*stub)(void*, const bmw::Parcel&)) {
    Handler h; h.object = app; h.stub = stub; app->addHandler(id, h);
}

/* ---------------- GPS RHMI data-model glue ---------------- */
typedef void (*AddDataUpdateHandler)(bmw::PluginApp*, unsigned, const Handler&);
typedef void (*ActivateDataUpdate)(bmw::PluginApp*, unsigned, bool);
typedef bool (*ReadWString)(const bmw::Parcel*, void*);
typedef void (*WStringFn)(void*);
typedef const unsigned short* (*WStringCStr)(const void*);
static struct { ActivateDataUpdate activate; ReadWString read; WStringFn ctor, dtor; WStringCStr c_str; int ok; } g_vd;

/* An update read as text (readWString), narrowed to char: 1, or 0 if it could not be read. */
static int sh_parcel_text(const bmw::Parcel& parcel, char* text, unsigned cap) {
    unsigned ws[4] = {0, 0, 0, 0};
    unsigned n = 0;
    g_vd.ctor(ws);
    const unsigned short* w = g_vd.read(&parcel, ws) ? g_vd.c_str(ws) : 0;
    for (; w && w[n] && n + 1 < cap; ++n) text[n] = (char)w[n];
    text[n] = 0;
    g_vd.dtor(ws);
    return w != 0;
}

static void sh_language_request(void* app);
/* From libcicplay's Connect (HMI thread), also the one auto-open makes, where no page has been opened yet. */
static void sh_location_activate(void* app) {
    if (!sh_menu_loaded) return;
    sh_language_request(app);
    if (g_vd.ok && app) g_vd.activate(static_cast<bmw::PluginApp*>(app), DATA_LOCATION, true);
}

/* ---------------- libcicplay HMI runtime binding ---------------- */
static const cpl_hmi_ops* sh_hmi = 0;
typedef void (*HmiLangFn)(int);
typedef void (*HmiStatusFn)(void*, const char*);
typedef int (*HmiSettingsFn)(void*, int);
typedef int (*HmiRunFn)(void (*)(void*), void*);
static HmiLangFn sh_hmi_lang = 0;       /* libcicplay's cicplay_hmi_lang (optional export) */
static HmiStatusFn sh_hmi_status = 0;   /* libcicplay's cicplay_hmi_status (optional export) */
static HmiSettingsFn sh_hmi_settings = 0;   /* libcicplay's cicplay_hmi_settings (optional export) */
static HmiRunFn sh_hmi_run = 0;         /* libcicplay's cicplay_hmi_run (optional export) */
static const char* sh_own_status = 0;   /* the shim's last own status text (English) while libcicplay is not loaded */
/* A status text of the shim's own. With libcicplay loaded it goes through it: translated there (the shim has no room
 * for those texts), and kept there as the newest status line, so a language change cannot bring back an older one. */
static void sh_status(void* app, const char* en) {
    if (sh_hmi_status) { sh_hmi_status(app, en); return; }
    sh_own_status = en;
    sh_ui(app, MODEL_STATUS, en);
}
static unsigned long sh_lib_mtx[16];
static int sh_lib_ready = 0;
static volatile int g_ao_quit = 0;

/* The status line while libcicplay is not loaded: the shim's own last text, or that it waits. */
static void sh_status_pre(void* app) {
    char b[64];
    b[cpl_word_put(b, 0, sizeof b, CPL_W_IDLE, sh_lang)] = 0;
    sh_ui(app, MODEL_STATUS, sh_own_status ? sh_own_status : b);
}

typedef const cpl_hmi_ops* (*HmiBindFn)(const cpl_hmi_host*);

static int load_hmi(void* app) {
    if (sh_lib_ready) pthread_mutex_lock(sh_lib_mtx);
    int ok = sh_hmi != 0;
    if (!ok) {
        cpl_hmi_host host;
        host.version = CPL_HMI_API_VERSION;
        host.app = sh_app ? (void*)sh_app : app;
        host.hmi_tid = sh_hmi_tid;
        host.hmi_pu = sh_hmi_pu;
        host.hmi_pu_fn = sh_hmi_pu_fn;
        host.logs_on = sh_logs;
        host.ui = &sh_ui;
        host.tick = &sh_tick;
        host.trigger_event = &sh_trigger_event;
        host.location_activate = &sh_location_activate;
        host.ui_rows = &sh_rows;
        host.ui_bool = &sh_bool;
#ifdef CPL_HMI_HOST_TEST
        const cpl_hmi_ops* ops = cicplay_hmi_bind(&host);
        if (ops && ops->version == CPL_HMI_API_VERSION) {
            sh_hmi_lang = &cicplay_hmi_lang; sh_hmi_status = &cicplay_hmi_status; sh_hmi_run = &cicplay_hmi_run;
            sh_hmi_settings = &cicplay_hmi_settings;
            sh_hmi = ops; ok = 1;
        }
#else
        if (!sh_file_exists(CPL_LIB)) { sh_clog("install: " CPL_LIB " missing"); sh_status(app, CPL_MSG_LIB_MISSING); }
        else {
            void* h = dlopen(CPL_LIB, 2 /* RTLD_NOW */);
            if (!h) { sh_clog("install: dlopen " CPL_LIB " failed"); sh_status(app, CPL_MSG_LIB_LOAD_FAILED); }
            else {
                HmiBindFn bind = (HmiBindFn)dlsym(h, "cicplay_hmi_bind");
                const cpl_hmi_ops* ops = bind ? bind(&host) : 0;
                if (ops && ops->version == CPL_HMI_API_VERSION) {
                    sh_hmi_lang = (HmiLangFn)dlsym(h, "cicplay_hmi_lang");
                    sh_hmi_status = (HmiStatusFn)dlsym(h, "cicplay_hmi_status");
                    sh_hmi_settings = (HmiSettingsFn)dlsym(h, "cicplay_hmi_settings");
                    sh_hmi_run = (HmiRunFn)dlsym(h, "cicplay_hmi_run");
                    sh_hmi = ops; ok = 1;   /* last: onLanguage and onSetting use the others as soon as it is set */
                }
                else { sh_clog("install: libcicplay's cicplay_hmi_bind missing or another API version"); sh_status(app, CPL_MSG_LIB_INCOMPATIBLE); }
            }
        }
#endif
        if (ok) {
            if (sh_hmi_status && sh_own_status) sh_hmi_status(0, sh_own_status);   /* libcicplay takes over the line */
            if (sh_hmi_lang && sh_cic_lang) sh_hmi_lang(sh_cic_lang);
        }
    }
    if (sh_lib_ready) pthread_mutex_unlock(sh_lib_mtx);
    return ok;
}

#ifdef CPL_HMI_HOST_TEST
/* Host test helper: bind CPPlugin's shim callbacks to cpl_hmi without clobbering
 * the test fixture's fake HmiMain profile or fake libcicplay pointers. */
static void hmi_test_bind(bmw::PluginApp* a) {
    sh_app = a;
    sh_hmi_tid = g_hmi_tid;
    sh_logs = g_logs;
    g_host.version = CPL_HMI_API_VERSION;
    g_host.app = a;
    g_host.hmi_tid = g_hmi_tid;
    g_host.hmi_pu = 0;
    g_host.hmi_pu_fn = 0;
    g_host.logs_on = g_logs;
    g_host.ui = &sh_ui;
    g_host.tick = &sh_tick;
    g_host.trigger_event = &sh_trigger_event;
    g_host.location_activate = &sh_location_activate;
    g_host.ui_rows = &sh_rows;
    g_host.ui_bool = &sh_bool;
    sh_hmi = &kHmiOps;
    sh_menu_loaded = 1;
    if (!g_ui_mtx_ready) g_ui_mtx_ready = (pthread_mutex_init(g_ui_mtx, 0) == 0);
    g_ui_status_sent = 0; g_ui_status_lang = -1; g_ui_status_app = 0;
}
#endif

/* ---------------- deferred plugin start (CPPlugin.xml on HDD) ---------------- */
/* HmiMain's CAppManager calls PluginApp::start() (vtable slot 2) at ~9.8 s into boot, which reads
 * DescFile into CLocalCommAdapter. Later (~17-21 s, HMI thread, once CHmiIntegrator and CMainMenuApp
 * are initialized), CHmiGenMain::start() calls PluginApp::activate() (vtable slot 4) for autoStart
 * plugins. Wrapping those two slots defers reading DescFile (/mnt/hbdebug/cpl/CPPlugin.xml) out of
 * early boot: start() returns true without opening the file so ManagedPluginApp reaches state 4, and
 * activate() runs the real start()+activate() on the HMI thread once the XML is present (or lets
 * ao_thread retry via libcicplay's cicplay_hmi_run() if the HDD mounted even later). */
typedef bool (*PluginAppBoolFn)(bmw::PluginApp*);
static unsigned long* sh_native_vt = 0;
static unsigned long sh_vt_buf[34]; /* [0]=offset-to-top, [1]=typeinfo, [2..33]=up to 32 primary virtual slots */
static PluginAppBoolFn sh_real_start = 0;
static PluginAppBoolFn sh_real_activate = 0;
static volatile int sh_hmi_ready = 0;   /* CHmiGenMain::start() reached activate() */
static volatile int sh_menu_posted = 0; /* deferred load job posted to HMI thread */
static volatile int sh_menu_no_hmi = 0; /* logged once if no HMI marshal on B0909/B1003 */
static long sh_menu_post_ms = 0;
static unsigned long sh_menu_mtx[16];
static int sh_menu_mtx_ready = 0;

static int sh_menu_load(bmw::PluginApp* app) {
    if (!app || sh_menu_loaded || g_ao_quit) return sh_menu_loaded;
    if (!sh_logs && sh_file_exists(CPL_LOGS_ON)) sh_logs = 1;
    if (!sh_file_exists(CPL_XML)) return 0;
    if (sh_menu_mtx_ready) pthread_mutex_lock(sh_menu_mtx);
    int already = sh_menu_loaded || !sh_app || g_ao_quit;
    if (!already && sh_native_vt) *reinterpret_cast<unsigned long**>(app) = sh_native_vt;
    if (sh_menu_mtx_ready) pthread_mutex_unlock(sh_menu_mtx);
    if (already) return sh_menu_loaded;
    if (!sh_real_start || !sh_real_start(app)) {
        sh_clog("[cpl.menu.start_failed] deferred plugin start failed");
        return 0;
    }
    /* On B0909 and B1009, CLocalCommAdapter::activateApp() returns 0 even on success, so
     * PluginApp::activate() returns false even when the HMI menu integrated cleanly.
     * start() returning true guarantees DescFile was read into CLocalCommAdapter. */
    if (sh_real_activate) sh_real_activate(app);
    sh_menu_loaded = 1;
    sh_menu_posted = 0;
    sh_clog("[cpl.menu.loaded] HMI menu loaded from " CPL_XML);
    return 1;
}

static void sh_menu_load_cb(void* arg) {
    sh_menu_posted = 0;
    sh_menu_load(static_cast<bmw::PluginApp*>(arg));
}

static bool sh_plugin_start(bmw::PluginApp*) {
    if (!sh_logs && sh_file_exists(CPL_LOGS_ON)) sh_logs = 1;
    sh_clog("[cpl.menu.defer] plugin start deferred until HMI ready");
    return true;
}

static bool sh_plugin_activate(bmw::PluginApp* app) {
    sh_hmi_ready = 1;
    if (!sh_menu_load(app) && sh_logs) sh_clog("[cpl.menu.wait_hdd] XML not ready at HMI start, waiting for HDD");
    return true;
}

static int sh_vt_install(bmw::PluginApp* app) {
    unsigned long* orig = *reinterpret_cast<unsigned long**>(app);
    if (!orig || !orig[2] || !orig[4]) return 0;
    sh_native_vt = orig;
    sh_real_start = reinterpret_cast<PluginAppBoolFn>(orig[2]);
    sh_real_activate = reinterpret_cast<PluginAppBoolFn>(orig[4]);
    sh_vt_buf[0] = orig[-2];
    sh_vt_buf[1] = orig[-1];
    for (unsigned i = 0; i < 32; ++i) {
        sh_vt_buf[2 + i] = orig[i];
        if (i >= 6 && orig[i] == (unsigned long)(-4L)) break;
    }
    sh_vt_buf[2 + 2] = reinterpret_cast<unsigned long>(&sh_plugin_start);
    sh_vt_buf[2 + 4] = reinterpret_cast<unsigned long>(&sh_plugin_activate);
    *reinterpret_cast<unsigned long**>(app) = &sh_vt_buf[2];
    return 1;
}

static void sh_menu_try_deferred() {
    if (sh_menu_loaded || !sh_hmi_ready || !sh_app || g_ao_quit) return;
    if (!sh_file_exists(CPL_XML)) return;
    if (!sh_logs && sh_file_exists(CPL_LOGS_ON)) sh_logs = 1;
    if (sh_menu_posted) {
        if (sh_mono_ms() - sh_menu_post_ms < 15000L) return;
        sh_menu_posted = 0;
    }
    if (load_hmi(0) && sh_hmi_run) {
        sh_menu_posted = 1;
        sh_menu_post_ms = sh_mono_ms();
        if (sh_hmi_run(&sh_menu_load_cb, sh_app)) {
            sh_clog("[cpl.menu.deferred] HMI menu load posted to HMI thread");
            return;
        }
        sh_menu_posted = 0;
    }
    /* Fallback when libcicplay / HMI executor is unavailable: B1009+ CHmiIntegrator marshals
     * cross-thread calls itself; B0909 (0x08a1c9f4) and B1003 (0x08aa2d50) do not. */
    if (sh_hmi_pu_fn == 0x08a1c9f4UL || sh_hmi_pu_fn == 0x08aa2d50UL) {
        if (!sh_menu_no_hmi) {
            sh_menu_no_hmi = 1;
            sh_clog("[cpl.menu.no_hmi] deferred HMI menu load skipped: no HMI executor on this build");
        }
        return;
    }
    sh_menu_load(sh_app);
}

/* ---------------- early HMI ProcUnit capture (on HMI thread at cpl_create) ---------------- */
/* Known IbaCurrentPU addresses across all supported HmiMain profiles (iba_profiles.h);
 * all share the exact 32-byte prologue of kIbaMarshalSigs[0]. Capturing the HMI thread's
 * ProcUnit here lets auto-open marshal Connect later without touching NOR flash for full
 * profile tables; cpl_hmi.cpp still verifies all 24 fingerprints before using it. */
/* Is [a, a + n) inside one of HmiMain's PT_LOAD segments? Its ELF header and program headers are mapped at its link
 * address 0x08040000 (the first PT_LOAD, as in every CIC HmiMain). kPuAddrs holds the later builds' addresses too, and an
 * older, smaller build has nothing mapped there (B0909-500-0920E ends at 0x08d0c2c4): reading one would end HmiMain. */
static int hmi_mapped(unsigned long a, unsigned long n) {
    const unsigned char* eh = (const unsigned char*)0x08040000UL;
    if (eh[0] != 0x7f || eh[1] != 'E' || eh[2] != 'L' || eh[3] != 'F') return 0;
    unsigned long phoff = *(const unsigned long*)(eh + 28);
    unsigned phentsize = *(const unsigned short*)(eh + 42), phnum = *(const unsigned short*)(eh + 44);
    if (phoff + (unsigned long)phnum * phentsize > 4096 || phentsize < 32) return 0;   /* within the header page */
    for (unsigned i = 0; i < phnum; ++i) {
        const unsigned long* ph = (const unsigned long*)(eh + phoff + i * phentsize);
        if (ph[0] == 1 /* PT_LOAD */ && a >= ph[2] && a + n <= ph[2] + ph[5]) return 1;
    }
    return 0;
}
static void capture_hmi_pu() {
    static const unsigned char kPuSig[32] = {
        0x86,0x2f,0xc6,0x2f,0xe6,0x2f,0x22,0x4f,0x12,0xc7,0x12,0xdc,0x0c,0x3c,0x12,0xd1,
        0x03,0x01,0xf3,0x6e,0x08,0x20,0x09,0x8d,0x00,0xe8,0x03,0x64,0x0f,0xd0,0xce,0x05
    };
    static const unsigned long kPuAddrs[] = {
        0x08d5c528UL, /* 9283417A (E9x) */
        0x08d5b544UL, /* B1107-501-1121A */
        0x08d5c930UL, /* B1107-501-1123S (F30), B1107-501-1123Q (Build 41) */
        0x08d330f8UL, /* B1103-500-1048A (C16A) */
        0x08d5b568UL, /* B1107-501-1123B (F10) */
        0x08c5c818UL, /* B1009-500-1019C */
        0x08d67328UL, /* B1203-490-1135A (9278067A, China) */
        0x08d67decUL, /* B1203-490-1143A (E89 China) */
        0x08d5bc28UL, /* B1107-501-1123C (F-series Japan) */
        0x08d68464UL, /* B1203-490-1215A (F-series China) */
        0x08d5514cUL, /* L5 B1107-501-1121A (Rolls-Royce) */
        0x08d61e90UL, /* L5 B1203-490-1207A (Rolls-Royce China) */
        0x08c5c450UL, /* B1009-500-1023BJ */
        0x08c5b7c0UL, /* B1009-500-1023C */
        0x08d331c4UL, /* B1103-500-1049A */
        0x08c5c454UL, /* B1009-500-1023AJ */
        0x08c5b7c4UL, /* B1009-500-1023B */
        0x08d5be30UL, /* B1107-501-1123I */
        0x08aa2d50UL, /* B1003-500-0947B */
        0x08a1c9f4UL, /* B0909-500-0920E */
        0x08d5c614UL, /* B1107-501-1123O */
    };
    typedef void* (*CurPuFn)();
    for (unsigned i = 0; i < sizeof kPuAddrs / sizeof kPuAddrs[0]; ++i) {
        if (!hmi_mapped(kPuAddrs[i], 32)) continue;
        const unsigned char* p = (const unsigned char*)kPuAddrs[i];
        unsigned j = 0;
        for (; j < 32 && p[j] == kPuSig[j]; ++j) {}
        if (j == 32) {
            sh_hmi_pu = ((CurPuFn)kPuAddrs[i])();
            sh_hmi_pu_fn = kPuAddrs[i];
            return;
        }
    }
}

/* ---------------- iDrive Map / Parcel unpacking -> cpl_hmi ---------------- */
typedef bmw::Map<unsigned, bmw::Variant> KeyMap;
typedef bmw::Delegate<bool, const KeyMap&, void, void, void> KeyHandler;
typedef bool (*ParcelReadU8)(const bmw::Parcel*, unsigned char&);
typedef unsigned (*ParcelAvail)(const bmw::Parcel*);
static ParcelReadU8 g_parcel_u8 = 0;
static ParcelAvail g_parcel_avail = 0;

static int map_bool(const KeyMap* map, unsigned key, int* out) {
    if (!map || reinterpret_cast<const unsigned*>(map)[1] == 0) return 0;
    unsigned hash = 0;
    const unsigned char* node = static_cast<const unsigned char*>(map->getAssocAt(key, hash));
    if (!node) return 0;
    const bmw::Variant* value = reinterpret_cast<const bmw::Variant*>(node + 12);
    const unsigned* container = *reinterpret_cast<const unsigned* const*>(value);
    if (!container || value->type() != 19) return 0;
    *out = reinterpret_cast<const unsigned char*>(container)[4] != 0;
    return 1;
}
static void key_sample(int focus, const KeyMap* map) {
    if (!sh_hmi) return;
    unsigned values[16], valid = 0;
    for (unsigned i = 0; i < 16; ++i) values[i] = 0;
    if (map && reinterpret_cast<const unsigned*>(map)[1] != 0) {
        for (unsigned i = 0; i < 16; ++i) {
            unsigned hash = 0;
            const unsigned char* node = static_cast<const unsigned char*>(map->getAssocAt(i, hash));
            if (!node) continue;
            const bmw::Variant* value = reinterpret_cast<const bmw::Variant*>(node + 12);
            const unsigned* container = *reinterpret_cast<const unsigned* const*>(value);
            if (!container) continue;
            unsigned type = value->type();
            if (type == 16 || type == 19) {
                values[i] = type == 19 ? reinterpret_cast<const unsigned char*>(container)[4] : container[1];
                if ((i == 11 && type == 16) || ((i == 4 || i == 12 || i == 13) && type == 19)) valid |= 1u << i;
            }
        }
    }
    if (!focus) sh_hmi->on_keys(values, valid);
    else {
        int has_val = (valid & (1u << 4)) != 0;
        sh_hmi->on_focus(has_val ? (values[4] != 0) : -1, has_val);
    }
}
static bool onKeys(void*, const KeyMap& map) { key_sample(0, &map); return false; }
static bool onFocus(void*, const KeyMap& map) { key_sample(1, &map); return false; }
static bool onVisible(void*, const KeyMap& map) {
    int vis = -1; map_bool(&map, CP_PARAM_VISIBLE, &vis);
    if (sh_hmi) sh_hmi->on_visible(vis);
    return false;
}
static bool onKeysParcel(void*, const bmw::Parcel& p) {
    unsigned values[16], valid = 0;
    for (unsigned i = 0; i < 16; ++i) values[i] = 0;
    unsigned avail = g_parcel_avail ? g_parcel_avail(&p) : 0;
    unsigned char b[6];
    int ok = g_parcel_u8 && avail == 6;
    for (unsigned i = 0; ok && i < 6; ++i) ok = g_parcel_u8(&p, b[i]);
    if (ok) {
        values[13] = b[0] != 0; values[12] = b[1] != 0;
        values[11] = ((unsigned)b[2] << 24) | ((unsigned)b[3] << 16) | ((unsigned)b[4] << 8) | b[5];
        valid = 7u << 11;
    } else if (avail == 4) {
        /* Older builds (B1003-500-0947B, B0909-500-0920E) deliver TerminalUI input on action 411
         * as a 4-byte big-endian uint32: rotary 13/14 once per detent, buttons/tilts {2, 8..12}
         * once on release/long-press with no separate press event, and skip events as 71..75. */
        unsigned char s4[4]; unsigned k = 0;
        while (g_parcel_u8 && k < 4 && g_parcel_u8(&p, s4[k])) ++k;
        if (k == 4) {
            unsigned type = ((unsigned)s4[0] << 24) | ((unsigned)s4[1] << 16) | ((unsigned)s4[2] << 8) | s4[3];
            if (type == 13u || type == 14u) {
                values[11] = type; values[12] = 1; values[13] = 0; valid = 7u << 11;
            } else if (type == 2u || (type >= 8u && type <= 12u)) {
                values[11] = type; values[12] = 1; values[13] = 0; valid = 7u << 11;
                if (sh_hmi) {
                    sh_hmi->on_keys(values, valid);
                    values[12] = 0;
                    sh_hmi->on_keys(values, valid);
                }
                return false;
            } else {
                sh_clog_val("TUI skip event on 411, type", (int)type);
                return false;
            }
        } else sh_clog_val("key parcel not decoded, bytes", (int)avail);
    } else sh_clog_val("key parcel not decoded, bytes", (int)avail);
    if (sh_hmi) sh_hmi->on_keys(values, valid);
    return false;
}
static bool onFocusParcel(void*, const bmw::Parcel& p) {
    int gained = -1; unsigned char b = 0;
    if (g_parcel_u8 && g_parcel_avail && g_parcel_avail(&p) == 1 && g_parcel_u8(&p, b)) gained = b != 0;
    if (sh_logs) sh_clog_val("focus event, gained (-1 not known)", gained);
    if (sh_hmi) sh_hmi->on_focus(gained, 0);
    return false;
}
static bool onVisibleParcel(void*, const bmw::Parcel& p) {
    int vis = -1; unsigned char b = 0;
    if (g_parcel_u8 && g_parcel_avail && g_parcel_avail(&p) == 1 && g_parcel_u8(&p, b)) vis = b != 0;
    if (sh_hmi) sh_hmi->on_visible(vis);
    return false;
}
static unsigned parcel_bytes(const bmw::Parcel& p, unsigned char* b, unsigned cap, char* hex, unsigned hexcap) {
    unsigned avail = g_parcel_avail ? g_parcel_avail(&p) : 0, n = 0;
    while (g_parcel_u8 && n < avail && n < cap && g_parcel_u8(&p, b[n])) ++n;
    static const char hx[] = "0123456789abcdef";
    unsigned k = 0;
    for (unsigned i = 0; i < n && k + 4 < hexcap; ++i) { hex[k++] = hx[b[i] >> 4]; hex[k++] = hx[b[i] & 15]; hex[k++] = ' '; }
    hex[k] = 0;
    return n;
}
static bool onTuiVideoParcel(void*, const bmw::Parcel& p) {
    if (!sh_logs) return false;
    unsigned char b[16]; char hex[64];
    parcel_bytes(p, b, sizeof b, hex, sizeof hex);
    char t[112]; unsigned k = sh_put_str(t, 0, "TUI video channel event (HmiMain's own TUI video, not ours): ");
    k = sh_put_str(t, k, hex); t[k] = 0; sh_clog(t);
    return false;
}

/* ---------------- "Dark mode" page (opened from Settings) ---------------- */
/* All of it in libcicplay (on_dark): the radio buttons, the line, the saved choice. A radio button's handler object is
 * its own byte of sh_dark_obj, so one stub tells the four apart. */
static unsigned char sh_dark_obj[DARK_MODES];
static bool onDarkFocus(void* obj, const KeyMap&) { if (sh_hmi) sh_hmi->on_dark(obj, CPL_DARK_SHOW); return false; }
static bool onDarkParcel(void* obj, const bmw::Parcel&) { if (sh_hmi) sh_hmi->on_dark(obj, CPL_DARK_SHOW); return false; }
static bool onDark(void* obj, const bmw::Parcel&) {
    void* app = sh_app;
    if (app && load_hmi(app)) sh_hmi->on_dark(app, (int)((unsigned char*)obj - sh_dark_obj));
    return true;
}

/* ---------------- the CIC's language ---------------- */
/* Two sources, both in mmi.language's numbers. First what HmiMain shows its own menus in, read from its text database
 * (sh_lang_menus). If that cannot be found, the RHMI request model 431 (mmi.language), registered and read like
 * vehicle.location: its answer can be late or never come, and it is asked for from the page only. Both are logged. */
static unsigned long* const* sh_textdb = 0;   /* HmiMain's TextDatabaseSubsystem::m_pInstance */
static unsigned long sh_textdb_vptr[3];       /* vptrs: the subsystem, and the two classes its database can be */
static int sh_menu_lang = 0;                   /* the last number read there, 0 none yet */
static int sh_lang_seen = 0;                  /* the last number mmi.language gave, 0 none yet */
static int sh_lang_tries = 0;                 /* how often mmi.language was asked for */
static void sh_textdb_init(void* self) {
    sh_textdb = 0;
    sh_textdb_vptr[0] = sh_textdb_vptr[1] = sh_textdb_vptr[2] = 0;
    unsigned long v0 = (unsigned long)dlsym(self, "_ZTV21TextDatabaseSubsystem");
    if (!v0) return;
    /* The language byte at +4 is IHmiResourceDatabase's (0xff, its INVALID_LANGUAGE, while none is set). Older builds
     * (B1003-500-0947B, B0909-0920E) have no IHmiResourceDatabase: their database holds a pointer at +4 and the
     * language further on, so there mmi.language alone gives the number. */
    if (!dlsym(self, "_ZN20IHmiResourceDatabase16INVALID_LANGUAGEE")) return;
    unsigned long v1 = (unsigned long)dlsym(self, "_ZTV16CHmiTextDatabase");
    unsigned long v2 = (unsigned long)dlsym(self, "_ZTV19CHmiZipTextDatabase");
    if (!v1 && !v2) return;
    sh_textdb_vptr[0] = v0 + 8;
    sh_textdb_vptr[1] = v1 ? v1 + 8 : 0;
    sh_textdb_vptr[2] = v2 ? v2 + 8 : 0;
    sh_textdb = (unsigned long* const*)dlsym(self, "_ZN21TextDatabaseSubsystem11m_pInstanceE");
}
/* The language of HmiMain's menu texts as mmi.language's number: subsystem {vptr, database}, database {vptr, language
 * byte}. 0 if an object is not there (yet), is not of the class expected or holds no language. */
static int sh_lang_menus() {
    const unsigned long* s = sh_textdb ? *(unsigned long* const volatile*)sh_textdb : 0;
    if (!s || ((unsigned long)s & 3) || s[0] != sh_textdb_vptr[0]) return 0;
    const unsigned long* db = (const unsigned long*)s[1];
    if (!db || ((unsigned long)db & 3) ||
        !((sh_textdb_vptr[1] && db[0] == sh_textdb_vptr[1]) || (sh_textdb_vptr[2] && db[0] == sh_textdb_vptr[2]))) return 0;
    int n = *((const volatile unsigned char*)db + 4);
    return cpl_lang_from_textdb(n, sh_textdb_vptr[2] && db[0] == sh_textdb_vptr[2]);
}
static void sh_lang_set(void* app, int cic) {
    sh_cic_lang = cic;
    sh_lang = cpl_lang_from_cic(cic);
    sh_clog_val("page language (0 en, 1 de, 2 fr, 3 it, 4 es, 5 nl, 6 pt, 7 pl, 8 ru, 9 zh)", sh_lang);
    if (!app) return;
    sh_buttons(app);
    if (!sh_hmi) sh_status_pre(app);
    else if (sh_hmi_lang) sh_hmi_lang(cic);   /* libcicplay re-sends the settings page and the newest status */
    sh_clog_val("page texts sent again, UTF-16", sh_wide_ok);
}
/* Any thread: every second (lang_thread), when the page opens and on an mmi.language answer. A number read too early
 * or out of date is put right a second later. */
static void sh_lang_sync(void* app) {
    int n = sh_lang_menus();
    if (n && n != sh_menu_lang) { sh_menu_lang = n; sh_clog_val("language of the CIC's menus", n); }
    if (!n && !sh_menu_lang) n = sh_lang_seen;
    if (n && n != sh_cic_lang) sh_lang_set(app, n);
}
static void* lang_thread(void*) {
    while (!g_ao_quit) {
        sh_lang_sync(sh_app);
        sleep(sh_cic_lang ? 5 : 1);
    }
    return 0;
}

typedef bool (*ReadU32)(const bmw::Parcel*, unsigned*);
static ReadU32 sh_read_u32 = 0;
static int sh_lang_model = 0;   /* 1 handler added */
/* The number in an update: readUInt32 first; if that is missing or gives nothing, the update read as text (as
 * vehicle.location is) with the number in decimal digits. */
static bool onLanguage(void* obj, const bmw::Parcel& parcel) {
    unsigned cic = 0;
    if (!sh_read_u32 || !sh_read_u32(&parcel, &cic) || !cic) {
        char t[8];
        cic = 0;
        if (g_vd.ok && sh_parcel_text(parcel, t, sizeof t))
            for (const char* d = t; *d >= '0' && *d <= '9'; ++d) cic = cic * 10 + (unsigned)(*d - '0');
    }
    sh_clog_val("mmi.language answer (0 = unreadable)", (int)cic);
    if (cic) sh_lang_seen = (int)cic;
    sh_lang_sync(obj);
    return true;
}
/* HMI thread. A request can go unanswered (at CIC start the page may open before HmiMain has the value), so it is made
 * again, at least 2 s later and 12 times at most. The first is repeated as it is; from the third on the model is
 * switched off first, in case HmiMain ignores a request for one that is on. Never once a number has come. */
static void sh_language_request(void* app) {
    static long last_ms = 0;
    if (!sh_lang_model || sh_lang_seen || !app || sh_lang_tries >= 12) return;
    long now = sh_mono_ms();
    if (sh_lang_tries && (unsigned long)(now - last_ms) < 2000UL) return;
    last_ms = now;
    ++sh_lang_tries;
    sh_clog_val("mmi.language: none yet, asked for, try", sh_lang_tries);
    bmw::PluginApp* a = static_cast<bmw::PluginApp*>(app);
    if (sh_lang_tries > 2) g_vd.activate(a, DATA_LANGUAGE, false);
    g_vd.activate(a, DATA_LANGUAGE, true);
}

/* ---------------- "Phones" pages: all in libcicplay (cpl_hmi.cpp) ---------------- */
static bool phones(void* obj, int what) {
    if (load_hmi(obj)) sh_hmi->on_phones(obj, what);
    return true;
}
template <int What> static bool onPhones(void* obj, const bmw::Parcel&) { return phones(obj, What); }
/* The list's action: the row pressed, from 0, as 4 bytes big-endian after the action's own 2 (read already, or not). */
static bool onPhoneRow(void* obj, const bmw::Parcel& p) {
    unsigned char b[6] = {0, 0, 0, 0, 0, 0}; unsigned avail = g_parcel_avail ? g_parcel_avail(&p) : 0, n = 0;
    while (g_parcel_u8 && (avail == 4 || avail == 6) && n < avail && g_parcel_u8(&p, b[n])) ++n;
    if (n == 6) { b[0] = b[2]; b[1] = b[3]; b[2] = b[4]; b[3] = b[5]; n = 4; }
    unsigned row = ((unsigned)b[0] << 24) | ((unsigned)b[1] << 16) | ((unsigned)b[2] << 8) | b[3];
    if (n != 4 || row >= CPL_PHONE_ROWS) { sh_clog_val("phones: list press not decoded, bytes", (int)avail); return true; }
    return phones(obj, CPL_PHONE_ROW + (int)row);
}
template <int What> static bool onPhonesFocus(void* obj, const KeyMap&) { if (sh_hmi) sh_hmi->on_phones(obj, What); return false; }
template <int What> static bool onPhonesParcel(void* obj, const bmw::Parcel&) { if (sh_hmi) sh_hmi->on_phones(obj, What); return false; }

static void sh_page_open(void* obj) {
    sh_language_request(obj);
    sh_lang_sync(obj);
    /* repeated here because logging may have been switched on after the lines above were due */
    sh_clog_val("page opened: language of the CIC's menus (0 = not found)", sh_menu_lang);
    sh_clog_val("page opened: mmi.language (0 = no answer)", sh_lang_seen);
    sh_clog_val("page opened: buttons sent in language", sh_lang);
    sh_buttons(obj);
    if (sh_hmi) sh_hmi->on_page_open(obj); else sh_status_pre(obj);
}
static bool onPageFocus(void* obj, const KeyMap&) { sh_page_open(obj); return false; }
static bool onPageParcel(void* obj, const bmw::Parcel&) { sh_page_open(obj); return false; }

/* ---------------- RHMI buttons & location ---------------- */
static bool onConnect(void* obj, const bmw::Parcel&) {
    sh_language_request(obj);
    if (load_hmi(obj)) sh_hmi->on_connect(obj);
    return true;
}
static bool onDisconnect(void* obj, const bmw::Parcel&) {
    if (sh_hmi) sh_hmi->on_disconnect(obj);
    return true;
}
/* Logging on or off, for the settings page (onSetting). Stays as it is if logs.on cannot be made or removed. */
static void sh_logs_toggle(void* obj) {
    if (sh_logs) {
        unlink(CPL_LOGS_ON);
        if (!sh_file_exists(CPL_LOGS_ON)) sh_logs = 0;
    } else {
        mkdir(CPL_LOGDIR, 0755);
        if (sh_touch(CPL_LOGS_ON, 0)) {
            sh_logs = 1;
            sh_clog("=== logs ON, CPPlugin " CPL_VERSION " ===");
        }
    }
    if (sh_hmi) sh_hmi->on_logs(obj, sh_logs);   /* redraws the settings list */
}
/* The Settings button and its rows (CPPlugin.xml 520..522, 525, 526): all of it in libcicplay (cicplay_hmi_settings), loaded
 * here as Connect does. Each action's handler object is its own byte of sh_set_obj, so one stub tells them apart. */
static unsigned char sh_set_obj[ACTION_SET_COUNT];
static bool onSetting(void* obj, const bmw::Parcel&) {
    void* app = sh_app;
    if (!app) return true;
    sh_language_request(app);
    if (!load_hmi(app)) return true;   /* load_hmi has put the reason in the status line */
    int i = (int)((unsigned char*)obj - sh_set_obj);
    if (i == 0) sh_logs = sh_file_exists(CPL_LOGS_ON);   /* as libcicplay does for the tick */
    if (sh_hmi_settings && sh_hmi_settings(app, i) == 1) sh_logs_toggle(app);
    return true;
}
static bool onLocation(void*, const bmw::Parcel& parcel) {
    char text[64];
    if (sh_parcel_text(parcel, text, sizeof text) && sh_hmi) sh_hmi->on_location(text);
    return true;
}

static void key_handlers(bmw::PluginApp* app) {
    typedef void (*AddMap)(bmw::PluginApp*, unsigned, const KeyHandler&);
    typedef void (*AddMapSub)(bmw::PluginApp*, unsigned, unsigned, const KeyHandler&);
    void* self = dlopen(0, 2);
    if (self) {
        g_parcel_u8 = (ParcelReadU8)dlsym(self, "_ZNK3bmw6Parcel9readUInt8ERh");
        g_parcel_avail = (ParcelAvail)dlsym(self, "_ZNK3bmw6Parcel9dataAvailEv");
    }
    { Handler t; t.object = app;
      t.stub = &onTuiVideoParcel; app->addHandler(CP_SCREEN, TUI_EVENT_VIDEOCHANNEL, t); }
    AddMap add_map = self ? (AddMap)dlsym(self, "_ZN3bmw9PluginApp17addHandlerWithMapEjRKNS_8DelegateIbRKNS_3MapIjNS_7VariantEEEvvvEE") : 0;
    AddMapSub add_map_sub = self ? (AddMapSub)dlsym(self, "_ZN3bmw9PluginApp17addHandlerWithMapEjjRKNS_8DelegateIbRKNS_3MapIjNS_7VariantEEEvvvEE") : 0;
    if (add_map && add_map_sub) {
        KeyHandler keys = {app, &onKeys}, focus = {app, &onFocus}, vis = {app, &onVisible}, page = {app, &onPageFocus}, dark = {app, &onDarkFocus};
        KeyHandler list = {app, &onPhonesFocus<CPL_PHONES_SHOW>}, one = {app, &onPhonesFocus<CPL_PHONE_SHOW>};
        KeyHandler del = {app, &onPhonesFocus<CPL_PHONE_DEL_SHOW>}, pair = {app, &onPhonesFocus<CPL_PAIR_SHOW>};
        KeyHandler add = {app, &onPhonesFocus<CPL_ADD_SHOW>};
        add_map(app, CP_KEYS, keys);
        add_map_sub(app, CP_SCREEN, 1, focus);
        add_map_sub(app, CP_SCREEN, CP_EVENT_VISIBLE, vis);
        add_map_sub(app, PAGE_MAIN, 1, page);
        add_map_sub(app, PAGE_MAIN_FIRST, 1, page);
        add_map_sub(app, PAGE_PHONES, 1, list);
        add_map_sub(app, PAGE_PHONES_FIRST, 1, list);
        add_map_sub(app, PAGE_PHONE, 1, one);
        add_map_sub(app, PAGE_PHONE_FIRST, 1, one);
        add_map_sub(app, PAGE_PHONE_DEL, 1, del);
        add_map_sub(app, PAGE_PHONE_DEL_FIRST, 1, del);
        add_map_sub(app, PAGE_PAIR, 1, pair);
        add_map_sub(app, PAGE_PAIR_FIRST, 1, pair);
        add_map_sub(app, PAGE_PAIR_CODE, 1, pair);
        add_map_sub(app, PAGE_PAIR_YES, 1, pair);  /* the cursor may skip the labels and land on Yes */
        add_map_sub(app, PAGE_ADD, 1, add);
        add_map_sub(app, PAGE_ADD_FIRST, 1, add);
        add_map_sub(app, PAGE_ADD_NEXT, 1, add);   /* the cursor may skip the label and land on Next */
        add_map_sub(app, PAGE_DARK, 1, dark);
        add_map_sub(app, PAGE_DARK_FIRST, 1, dark);
        sh_clog("key handlers: addHandlerWithMap");
        return;
    }
    Handler h; h.object = app;
    h.stub = &onKeysParcel; app->addHandler(CP_KEYS, h);
    h.stub = &onFocusParcel; app->addHandler(CP_SCREEN, 1, h);
    h.stub = &onVisibleParcel; app->addHandler(CP_SCREEN, CP_EVENT_VISIBLE, h);
    h.stub = &onPageParcel; app->addHandler(PAGE_MAIN, 1, h); app->addHandler(PAGE_MAIN_FIRST, 1, h);
    h.stub = &onPhonesParcel<CPL_PHONES_SHOW>; app->addHandler(PAGE_PHONES, 1, h); app->addHandler(PAGE_PHONES_FIRST, 1, h);
    h.stub = &onPhonesParcel<CPL_PHONE_SHOW>; app->addHandler(PAGE_PHONE, 1, h); app->addHandler(PAGE_PHONE_FIRST, 1, h);
    h.stub = &onPhonesParcel<CPL_PHONE_DEL_SHOW>; app->addHandler(PAGE_PHONE_DEL, 1, h); app->addHandler(PAGE_PHONE_DEL_FIRST, 1, h);
    h.stub = &onPhonesParcel<CPL_PAIR_SHOW>; app->addHandler(PAGE_PAIR, 1, h); app->addHandler(PAGE_PAIR_FIRST, 1, h);
    app->addHandler(PAGE_PAIR_CODE, 1, h); app->addHandler(PAGE_PAIR_YES, 1, h);
    h.stub = &onPhonesParcel<CPL_ADD_SHOW>; app->addHandler(PAGE_ADD, 1, h); app->addHandler(PAGE_ADD_FIRST, 1, h);
    app->addHandler(PAGE_ADD_NEXT, 1, h);
    h.stub = &onDarkParcel; app->addHandler(PAGE_DARK, 1, h); app->addHandler(PAGE_DARK_FIRST, 1, h);
    sh_clog_val("key handlers: Parcel (no addHandlerWithMap), readers found", g_parcel_u8 && g_parcel_avail);
}

static void location_init(bmw::PluginApp* app) {
    void* self = dlopen(0, 2);
    AddDataUpdateHandler addh = 0;
    if (self) {
        addh = (AddDataUpdateHandler)dlsym(self, "_ZN3bmw9PluginApp20addDataUpdateHandlerEjRKNS_8DelegateIbRKNS_6ParcelEvvvEE");
        g_vd.activate = (ActivateDataUpdate)dlsym(self, "_ZN3bmw9PluginApp18activateDataUpdateEjb");
        g_vd.read = (ReadWString)dlsym(self, "_ZNK3bmw6Parcel11readWStringERNS_11BasicStringItEE");
        g_vd.ctor = (WStringFn)dlsym(self, "_ZN3bmw11BasicStringItEC1Ev");
        g_vd.dtor = (WStringFn)dlsym(self, "_ZN3bmw11BasicStringItED1Ev");
        g_vd.c_str = (WStringCStr)dlsym(self, "_ZNK3bmw11BasicStringItE5c_strEv");
        sh_read_u32 = (ReadU32)dlsym(self, "_ZNK3bmw6Parcel10readUInt32ERj");
        sh_wide_init(self);
        sh_textdb_init(self);
        sh_list_init(self);
    }
    if (addh && g_vd.activate && g_vd.read && g_vd.ctor && g_vd.dtor && g_vd.c_str) {
        Handler h; h.object = app; h.stub = &onLocation;
        addh(app, DATA_LOCATION, h);
        g_vd.ok = 1;
    }
    if (addh && g_vd.activate && (sh_read_u32 || g_vd.ok)) {
        Handler h; h.object = app; h.stub = &onLanguage;
        addh(app, DATA_LANGUAGE, h);
        sh_lang_model = 1;
    }
    sh_clog_val("GPS, mmi.language, UTF-16, menu texts", g_vd.ok * 1000 + sh_lang_model * 100 + sh_wide_ok * 10 + (sh_textdb != 0));
}

/* ---------------- HmiMain's voice-key handler, remembered before another plugin hooks it ---------------- */
/* AAPlugin hooks the voice key at its first Connect (autoconnect, ~10 s after its create) and keeps it; a CarPlay
 * session (wireless: well after that) then finds AAPlugin's hook in the entry and needs HmiMain's handler from
 * CPL_PTT_STOCK to go in front of it (cpl_hmi.cpp mfl_btn_install). The entry is read at create, where nothing has
 * hooked it yet (only a value in HmiMain's text is kept), and the file is written from the auto-open thread (no file
 * I/O on the HMI thread for it). Nothing is written to HmiMain; libcicplay checks the handler with ptt_scan before
 * using it. */
static const unsigned long* g_ptt_vt = 0;
static unsigned long g_ptt_h = 0;
static void ptt_stock_capture(void* self) {
    const unsigned long* vt = self ? (const unsigned long*)dlsym(self, CPL_PTT_VTABLE_SYM) : 0;
    unsigned long h = vt ? vt[8] : 0;                       /* vtable symbol + 32 bytes */
    if (vt && stock_code_ptr(h)) { g_ptt_vt = vt; g_ptt_h = h; }
}
static int ptt_stock_write() {
    if (!g_ptt_vt) return 1;
    if (!stock_save(CPL_PTT_STOCK, g_ptt_vt, g_ptt_h)) return 0;
    sh_clog_val("voice key: HmiMain's handler remembered", (int)g_ptt_h);
    g_ptt_vt = 0;
    return 1;
}

/* ---------------- early-boot nosvs.on + auto-open thread ---------------- */
/* Runs at ~9-10 s after boot (before the auto-open thread's wait and well before iSpeech starts). */
static void nosvs_apply() {
    if (!sh_file_exists(CPL_NOSVS_ON)) return;
    if (!sh_file_exists(CPL_AUXSRC)) { sh_clog("nosvs.on: auxsrc not on the CIC"); return; }
    int pid = spawnl(P_NOWAIT, CPL_AUXSRC, CPL_AUXSRC, "nosvs", (char*)0);
    if (pid <= 0) { sh_clog_val("nosvs.on: auxsrc nosvs spawn failed, pid", pid); return; }
    sh_clog_val("nosvs.on: auxsrc nosvs spawned, pid", pid);
    long t0 = sh_mono_ms();
    int st = -1;
    while (!g_ao_quit) {
        int r = waitpid(pid, &st, WNOHANG);
        if (r == pid) {
            sh_clog_val("nosvs.on: auxsrc nosvs status", st);
            sh_clog_val("nosvs.on: auxsrc nosvs ms", (int)(sh_mono_ms() - t0));
            return;
        }
        if (r < 0) { sh_clog("nosvs.on: waitpid failed"); return; }
        if (sh_mono_ms() - t0 > 10000L) { sh_clog("nosvs.on: auxsrc nosvs did not end in 10 s"); return; }
        struct timespec ts = { 0, 100000000L };
        nanosleep(&ts, 0);
    }
}

/* ---------------- early io-usb ---------------- */
/* The CIC's process starter runs io-usb in its package CPL_STARTER_PKG, which the CIC's start manager asks for only
 * once the navigation map is ready (~33 s into a CIC start; io-usb's device ~39 s). With Auto-open on, the auto-open
 * thread makes that same request itself, as its first step (~10 s); the start manager's own request later finds the
 * package running. The starter's client interface on CPL_STARTER_START: devctl STARTER_PACKAGE_COUNT
 * (out: u32), devctl STARTER_PACKAGE_INFO (STARTER_INFO_BYTES; in: u32 index at +0; out: +0 requested state,
 * +4 current state, +8 name), and a request = write {u32 command, u32 package index}. Requests are global (anyone's
 * stop would stop it): only STARTER_RUN is ever written. Each call is answered at once by the starter, and this runs on
 * the auto-open thread, never on HmiMain's. */
static const unsigned STARTER_PACKAGE_COUNT = 0x40040504u, STARTER_PACKAGE_INFO = 0xC5180507u;
enum { STARTER_INFO_BYTES = 0x518, STARTER_NAME_AT = 8, STARTER_NAME_MAX = 256, STARTER_MAX_PACKAGES = 512,
       STARTER_RUN = 2, STARTER_POST_STARTING = 4 };
enum { EARLY_NOT_ASKED, EARLY_REQUESTED, EARLY_RUNNING, EARLY_FAILED };
static int sh_usb_logged = 0;
static void early_log(const char* code_text, int a, const char* b_tag, int b) {
    if (!sh_logs) return;
    char m[200]; unsigned n = sh_put_str(m, 0, code_text);
    if (a >= 0) n = sh_put_int(m, n, a);
    if (b_tag) { n = sh_put_str(m, n, b_tag); n = sh_put_int(m, n, b); }
    m[n] = 0;
    sh_clog(m);
}
/* io-usb's device seen for the first time (each second of the auto-open thread until libcicplay is loaded). */
static void early_usb_seen() {
    if (sh_usb_logged || !sh_file_exists(CPL_IO_USB)) return;
    sh_usb_logged = 1;
    early_log("[cpl.iousb.up] io-usb up", -1, 0, 0);
}
static int early_find(int fd, unsigned* index, unsigned* requested, unsigned* state) {
    static unsigned info[STARTER_INFO_BYTES / 4];   /* static: 1.3 KB kept off the thread's stack (used once) */
    unsigned count = 0;
    int rc = devctl(fd, (int)STARTER_PACKAGE_COUNT, &count, sizeof count, 0);
    if (rc != 0 || !count || count > STARTER_MAX_PACKAGES) {
        early_log("[cpl.iousb.count_failed] early io-usb: no package count, rc=", rc, " count=", (int)count);
        return EARLY_FAILED;
    }
    for (unsigned i = 0; i < count; ++i) {
        for (unsigned k = 0; k < STARTER_INFO_BYTES / 4; ++k) info[k] = 0;
        info[0] = i;
        rc = devctl(fd, (int)STARTER_PACKAGE_INFO, info, STARTER_INFO_BYTES, 0);
        if (rc != 0) { early_log("[cpl.iousb.info_failed] early io-usb: no package info for index ", (int)i, " rc=", rc); return EARLY_FAILED; }
        const char* name = (const char*)info + STARTER_NAME_AT;
        const char* want = CPL_STARTER_PKG;
        unsigned k = 0;
        while (k < STARTER_NAME_MAX && want[k] && name[k] == want[k]) ++k;
        if (want[k] || k >= STARTER_NAME_MAX || name[k]) continue;
        *index = i; *requested = info[0]; *state = info[1];
        return EARLY_REQUESTED;
    }
    early_log("[cpl.iousb.not_found] early io-usb: no " CPL_STARTER_PKG " among packages: ", (int)count, 0, 0);
    return EARLY_FAILED;
}
/* EARLY_REQUESTED: the run request was written (the only case in which the auto-open thread shortens its wait). */
static int early_request() {
    if (sh_file_exists(CPL_AUTO_OFF) || sh_file_exists(CPL_AUTO_MARK)) {
        early_log("[cpl.iousb.not_asked] early io-usb: not asked, Auto-open is off", -1, 0, 0);
        return EARLY_NOT_ASKED;
    }
    int fd = open(CPL_STARTER_START, O_WRONLY);
    if (fd < 0) { early_log("[cpl.iousb.open_failed] early io-usb: open " CPL_STARTER_START " failed, errno=", errno, 0, 0); return EARLY_FAILED; }
    unsigned idx = 0, requested = 0, state = 0;
    int r = early_find(fd, &idx, &requested, &state), e = -1;
    const char* said = 0;
    if (r == EARLY_REQUESTED) {
        if (state == STARTER_RUN || state == STARTER_POST_STARTING) { r = EARLY_RUNNING; said = "[cpl.iousb.running] -> already running"; }
        else if (requested == STARTER_RUN) { r = EARLY_RUNNING; said = "[cpl.iousb.running] -> already requested"; }
        else {
            unsigned req[2]; req[0] = STARTER_RUN; req[1] = idx;
            if (write(fd, req, sizeof req) == (int)sizeof req) said = "[cpl.iousb.requested] -> requested";
            else { e = errno; r = EARLY_FAILED; said = "[cpl.iousb.write_failed] -> request failed, errno="; }
        }
    }
    close(fd);
    if (said && sh_logs) {
        /* "[code] early io-usb: FOURTH_PHASE index N state S -> what": the code first, as on every coded line */
        const char* what = said; while (*what && *what != ' ') ++what;
        char m[160]; unsigned n = 0;
        for (const char* p = said; p < what; ++p) m[n++] = *p;
        n = sh_put_str(m, n, " early io-usb: " CPL_STARTER_PKG " index "); n = sh_put_int(m, n, (int)idx);
        n = sh_put_str(m, n, " state "); n = sh_put_int(m, n, (int)state); n = sh_put_str(m, n, what); m[n] = 0;
        early_log(m, e, 0, 0);
    }
    return r;
}

/* The marker of an automatic start that the last CIC run did not finish (cpl_paths.h). 1: taken for a crash, the marker
 * stays and Auto-open is off. 0: no marker, or the first one cut short: it is taken away and Auto-open goes on.
 * CPL_AUTO_RETRY is on the HDD before the marker goes: cut short in between, the next CIC start finds both, so off. */
static int sh_auto_crash() {
    static int judged = 0;
    if (!sh_file_exists(CPL_AUTO_MARK)) return 0;
    if (judged) return 1;
    judged = 1;
    if (auto_mark_core_new()) { sh_clog("[cpl.auto.crash] auto-open: HmiMain crashed during the last automatic start -> off"); return 1; }
    if (sh_file_exists(CPL_AUTO_RETRY)) { sh_clog("[cpl.auto.unfinished] auto-open: two automatic starts in a row did not finish -> off"); return 1; }
    if (!sh_touch(CPL_AUTO_RETRY, 1) || unlink(CPL_AUTO_MARK) != 0) {
        sh_clog_val("[cpl.auto.retry_failed] auto-open: autostart.run not replaced -> off, errno", errno);
        return 1;
    }
    sh_clog("[cpl.auto.retry] auto-open: the last automatic start did not finish (CIC switched off?), trying once more");
    return 0;
}

static void* ao_thread(void*) {
    sh_auto_crash();   /* first: early_request() asks for nothing while the marker is there */
    int early = early_request();   /* asks nothing (logged) while Auto-open is off */
    int ptt_ok = ptt_stock_write();
    nosvs_apply();
    /* The wait lets HmiMain finish its own start before libcicplay is loaded and a Connect can be posted. With io-usb
       asked for early it is cut to CPL_AUTO_EARLY_DELAY_S: io-usb then comes ~5 s after create, the default wait would
       throw that gain away. */
    int delay = early == EARLY_REQUESTED ? CPL_AUTO_EARLY_DELAY_S : CPL_AUTO_DELAY_S;
    for (int i = 0; i < delay && !g_ao_quit; ++i) {
        sleep(1);
        early_usb_seen();
        if (!ptt_ok) ptt_ok = ptt_stock_write();           /* /mnt/hbdebug not there yet */
    }
    if (g_ao_quit || !sh_app) return 0;
    /* Again, should the HDD not have been there at create: with Connect pressed already the loop below is skipped, and
       ao_loop only looks whether the marker is there. */
    sh_auto_crash();
    int lib_failed = 0;
    while (!g_ao_quit && sh_app && (!sh_menu_loaded || !sh_hmi)) {
        if (!sh_menu_loaded) {
            sh_menu_try_deferred();
            if (!sh_menu_loaded) { sleep(1); continue; }
        }
        if (sh_hmi) break;
        int crash = sh_auto_crash();
        int off = sh_file_exists(CPL_AUTO_OFF);
        early_usb_seen();
        /* Not only once io-usb is up: loading takes about 2 s while the CIC starts, and is done by then. Its loop waits
           for io-usb. */
        if (!crash && !off && !lib_failed) {
            if (load_hmi(0)) { sh_clog("auto-open: libcicplay loaded"); break; }
            lib_failed = 1;
            sh_clog("auto-open: libcicplay not usable");
        }
        sleep(1);
    }
    if (!g_ao_quit && sh_app && sh_hmi && sh_menu_loaded) {
        sh_auto_crash();   /* HDD may have mounted after the initial delay */
        sh_hmi->ao_loop(&g_ao_quit);
    }
    return 0;
}

} /* anonymous namespace */

extern "C" void* cpl_create(bmw::IDispatcher& dispatcher, const char* name,
                            const bmw::Bundle& dependencies, const bmw::Bundle& parameters) {
    if (!name || !*name) return 0;
    bmw::PluginApp* app = new bmw::PluginApp(dispatcher, bmw::BasicString<char>(name), dependencies, parameters);
    if (!app) return 0;
    sh_logs = sh_file_exists(CPL_LOGS_ON);
    if (sh_logs) mkdir(CPL_LOGDIR, 0755);   /* not there before the first Connect: the lines below would be lost */
    sh_add(app, ACTION_CONNECT, &onConnect);
    sh_add(app, ACTION_DISCONNECT, &onDisconnect);
    for (int i = 0; i < ACTION_SET_COUNT; ++i) {
        Handler h; h.object = &sh_set_obj[i]; h.stub = &onSetting;
        app->addHandler(i < ACTION_SET_ROWS ? ACTION_SET_FIRST + i : ACTION_SET_MORE + i - ACTION_SET_ROWS, h);
    }
    for (int m = 0; m < DARK_MODES; ++m) { Handler h; h.object = &sh_dark_obj[m]; h.stub = &onDark; app->addHandler(ACTION_DARK_FIRST + m, h); }
    sh_add(app, ACTION_PHONES, &onPhones<CPL_PHONES_OPEN>);
    sh_add(app, ACTION_PHONE_LIST, &onPhoneRow);
    sh_add(app, ACTION_PHONE_ADD, &onPhones<CPL_PHONES_ADD>);
    sh_add(app, ACTION_PHONE_CONNECT, &onPhones<CPL_PHONE_CONNECT>);
    sh_add(app, ACTION_PHONE_MAIN, &onPhones<CPL_PHONE_MAIN>);
    sh_add(app, ACTION_PHONE_REMOVE, &onPhones<CPL_PHONE_REMOVE>);
    sh_add(app, ACTION_PHONE_DEL_YES, &onPhones<CPL_PHONE_DEL_YES>);
    sh_add(app, ACTION_PHONE_DEL_NO, &onPhones<CPL_PHONE_DEL_NO>);
    sh_add(app, ACTION_PAIR_YES, &onPhones<CPL_PAIR_YES>);
    sh_add(app, ACTION_PAIR_NO, &onPhones<CPL_PAIR_NO>);
    sh_add(app, ACTION_ADD_NEXT, &onPhones<CPL_ADD_NEXT>);
    key_handlers(app);
    ptt_stock_capture(dlopen(0, 2));
    location_init(app);
    sh_hmi_tid = pthread_self();
    sh_ui_ready = (pthread_mutex_init(sh_ui_mtx, 0) == 0);
    sh_lib_ready = (pthread_mutex_init(sh_lib_mtx, 0) == 0);
    sh_menu_mtx_ready = (pthread_mutex_init(sh_menu_mtx, 0) == 0);
    sh_hmi_ready = 0;
    sh_menu_loaded = 0;
    sh_menu_posted = 0;
    sh_menu_no_hmi = 0;
    sh_native_vt = 0;
    sh_real_start = 0;
    sh_real_activate = 0;
    if (!sh_vt_install(app)) sh_menu_loaded = 1;
    unlink(CPL_ROUTE_LOCK);   /* left by an HmiMain that died while CarPlay held the route */
    sh_app = app;
    capture_hmi_pu();
    g_ao_quit = 0;
    sh_spawn(&lang_thread);
    sh_spawn(&ao_thread);     /* runs nosvs_apply(), then sleeps CPL_AUTO_DELAY_S */
    return app;
}

extern "C" void cpl_destroy(void* app) {
    if (!app) return;
    g_ao_quit = 1;
    if (sh_menu_mtx_ready) pthread_mutex_lock(sh_menu_mtx);
    sh_app = 0;
    if (sh_native_vt) *reinterpret_cast<unsigned long**>(app) = sh_native_vt;
    if (sh_menu_mtx_ready) pthread_mutex_unlock(sh_menu_mtx);
    if (sh_hmi) sh_hmi->destroy();
    typedef void (*DeletingDestructor)(void*);
    DeletingDestructor* nativeVtable = *reinterpret_cast<DeletingDestructor**>(app);
    nativeVtable[1](app);     /* native deleting destructor: framework allocator + cleanup */
}

extern "C" {
struct CicPluginAppInfo {
    unsigned int opaque[3];
    void* (*create)(bmw::IDispatcher&, const char*, const bmw::Bundle&, const bmw::Bundle&);
    void (*destroy)(void*);
};
typedef char descriptor_must_be_20_bytes[sizeof(CicPluginAppInfo) == 20 ? 1 : -1];
CicPluginAppInfo pluginAppInfo = {{0, 0, 0}, &cpl_create, &cpl_destroy};
}
