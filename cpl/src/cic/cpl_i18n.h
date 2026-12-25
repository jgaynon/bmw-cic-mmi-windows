/* Page texts in the CIC's own language.
 *
 * Where the language comes from: CPPlugin.cpp reads which one HmiMain shows its
 * own menus in, or asks the RHMI request model 431 of type mmi.language
 * (CPPlugin.xml) if it cannot. cpl_lang_from_textdb() turns the first into
 * mmi.language's numbers, and cpl_lang_from_cic() turns those into one of the
 * CPL_LANG_* columns below.
 *
 * Code and plugin.log keep using the English of cpl_messages.h; a text is
 * only swapped when it goes to the page. Two groups: the button labels and
 * the idle status (kCplWords, by number, also in CPPlugin.so), and the
 * status texts (kCplTr, by their English, libcicplay.so only). A status text
 * without a row stays English. A row whose English ends in %s matches every
 * text that starts like it, and the part that fills the %s is looked up too.
 *
 * UTF-8, no BOM. Short is better: the page cuts what does not fit. */
#ifndef CPL_I18N_H
#define CPL_I18N_H

#include "cpl_messages.h"

enum {
    CPL_LANG_EN = 0, CPL_LANG_DE, CPL_LANG_FR, CPL_LANG_IT, CPL_LANG_ES,
    CPL_LANG_NL, CPL_LANG_PT, CPL_LANG_PL, CPL_LANG_RU, CPL_LANG_ZH, CPL_LANGS
};

/* The CIC's language number (mmi.language's numbers) -> column. Mapped are 1 de, 2 and 3 en, 4 es, 5 it,
 * 6 fr, 7 and 8 nl, 11 zh-Hans, 14 ru, 15 fr (Canada), 16 es (US), 17 pt, 18 pl; every other number,
 * 13 (Japanese) too, is shown in English. */
static int cpl_lang_from_cic(int cic) {
    static const unsigned char kByCic[19] = {
        CPL_LANG_EN, CPL_LANG_DE, CPL_LANG_EN, CPL_LANG_EN, CPL_LANG_ES, CPL_LANG_IT, CPL_LANG_FR, CPL_LANG_NL,
        CPL_LANG_NL, CPL_LANG_EN, CPL_LANG_EN, CPL_LANG_ZH, CPL_LANG_EN, CPL_LANG_EN, CPL_LANG_RU, CPL_LANG_FR,
        CPL_LANG_ES, CPL_LANG_PT, CPL_LANG_PL
    };
    return cic >= 0 && cic < (int)sizeof kByCic ? kByCic[cic] : CPL_LANG_EN;
}

/* The language byte of HmiMain's text database -> mmi.language's number, 0 if it is none (mmi.language
 * has 1 to 23). CHmiTextDatabase has 14 and 17 the other way round: HmiMain B1107-501-1123S sets it from
 * the MMI language through a table that swaps the two (Russian 14 becomes 17, Portuguese 17 becomes 14).
 * CHmiZipTextDatabase (zip set) has mmi.language's order, by its file names (14 ru.txt, 17 pt.txt). */
static inline int cpl_lang_from_textdb(int n, int zip) {
    if (n < 1 || n > 23) return 0;
    if (!zip && (n == 14 || n == 17)) return n == 14 ? 17 : 14;
    return n;
}

/* Group 1, in CPPlugin.so (NOR flash, so no pointers: one string) and in libcicplay.so: the three button labels
 * and the status line while there is nothing to say. A line per language (en first, then de fr it es nl pt pl ru zh-Hans),
 * CPL_WORDS words on each, in CPL_W_* order, separated by '|'. */
enum { CPL_W_BTN_CONNECT, CPL_W_BTN_DISCONNECT, CPL_W_BTN_SETTINGS, CPL_W_IDLE, CPL_WORDS };
static const char kCplWords[] =
    CPL_MSG_BTN_CONNECT "|" CPL_MSG_BTN_DISCONNECT "|" CPL_MSG_BTN_SETTINGS "|" CPL_MSG_IDLE "\n"   /* en */
    "Verbinden|Trennen|Einstellungen|Wartet\n"   /* de */
    "Connexion|Déconnexion|Réglages|En attente\n"   /* fr */
    "Collega|Scollega|Impostazioni|In attesa\n"   /* it */
    "Conectar|Desconectar|Ajustes|En espera\n"   /* es */
    "Verbinden|Loskoppelen|Instellingen|Wacht\n"   /* nl */
    "Ligar|Desligar|Definições|Em espera\n"   /* pt */
    "Połącz|Rozłącz|Ustawienia|Oczekiwanie\n"   /* pl */
    "Подключить|Отключить|Настройки|Ожидайте\n"   /* ru */
    "连接|断开|设置|等待\n";   /* zh-Hans */


/* Appends word (CPL_W_*) in lang to out (at most cap - 1 bytes in all); returns the new length. */
static unsigned cpl_word_put(char *out, unsigned len, unsigned cap, int word, int lang) {
    const char *s = kCplWords;
    int skip = (lang > CPL_LANG_EN && lang < CPL_LANGS ? lang : CPL_LANG_EN) * CPL_WORDS + word;
    for (; skip > 0 && *s; ++s)
        if (*s == '|' || *s == '\n') --skip;
    while (*s && *s != '|' && *s != '\n' && len + 1 < cap) out[len++] = *s++;
    return len;
}

#ifndef CPL_I18N_SHIM_ONLY
/* Group 2, only in libcicplay.so: everything else the page can show. A row: the English, then the nine translations
 * in one string, separated by '|', in the order de|fr|it|es|nl|pt|pl|ru|zh-Hans. */
struct cpl_tr { const char *en; const char *tr; };
static const struct cpl_tr kCplTr[] = {
    /* the shim's own status texts (sent through libcicplay once it is loaded) */
    {CPL_MSG_LIB_MISSING, "Installation fehlerhaft|Installation endommagée|Installazione corrotta|Instalación corrupta|Installatie is beschadigd|Instalação corrompida|Instalacja uszkodzona|Файлы установки повреждены|安装损坏"},
    {CPL_MSG_LIB_INCOMPATIBLE, "Installation passt nicht|Installation non prise en charge|Installazione non supportata|Instalación no admitida|Installatie niet ondersteund|Instalação não suportada|Instalacja nieobsługiwana|Установка не поддерживается|安装不受支持"},
    /* starting */
    {CPL_MSG_UNSUPPORTED_VERSION, "CIC-Version nicht unterstützt|Version du CIC non prise en charge|Versione del CIC non supportata|Versión del CIC no admitida|Deze CIC-versie wordt niet ondersteund|Versão do CIC não suportada|Ta wersja CIC nie jest obsługiwana|Неподдерживаемая версия CIC|不支持的CIC版本"},
    {CPL_MSG_CONNECT_USB, "iPhone über USB anschließen|Reliez l'iPhone par USB|Collegare l'iPhone tramite USB|Conecte el iPhone por USB|Sluit de iPhone aan via USB|Ligue o iPhone via USB|Podłącz iPhone'a kablem USB|Подключите iPhone через USB|请用USB连接iPhone"},
    {CPL_MSG_CONNECT_AUTO, "CarPlay wird gestartet...|Lancement de CarPlay...|CarPlay in avvio...|Abriendo CarPlay...|CarPlay wordt gestart...|A abrir o CarPlay...|Uruchamiam CarPlay...|Запуск CarPlay...|正在启动CarPlay..."},
    {CPL_MSG_ALREADY_RUNNING, "Läuft schon|Déjà lancé|È già avviato|Ya está en marcha|Is al actief|Já está a correr|Już uruchomione|Уже запущено|已在运行"},
    {CPL_MSG_START_ERROR, "CarPlay startet nicht|CarPlay n'a pas pu démarrer|Impossibile avviare CarPlay|No se pudo iniciar CarPlay|CarPlay kon niet starten|Não foi possível iniciar o CarPlay|Nie udało się uruchomić CarPlay|Не удалось запустить CarPlay|CarPlay启动失败"},
    {CPL_MSG_THREAD_ERROR, "Fehler im Thread|Erreur de tâche|Errore del thread|Error en el hilo|Fout in thread|Erro na thread|Błąd w wątku|Ошибка в потоке|线程错误"},
    {CPL_MSG_CLOSING, "Wird geschlossen...|Fermeture en cours...|Chiusura in corso...|Cerrando...|Bezig met sluiten...|A encerrar...|Zamykam...|Закрывается...|正在关闭..."},
    {CPL_MSG_DSP_LINK_FAILED, "Videoverbindung fehlgeschlagen|Liaison vidéo en échec|Collegamento video non riuscito|Falló el enlace de vídeo|Videokoppeling mislukt|A ligação de vídeo falhou|Połączenie wideo nie powiodło się|Сбой видеоканала|视频连接失败"},
    /* the CIC's side */
    {CPL_MSG_CIC_NOT_RESPONDING_RETRY, "Keine Reaktion, bitte wiederholen|Aucune réponse, réessayez|Nessuna risposta, riprovare|No responde, vuelva a intentarlo|Reageert niet, probeer het nog eens|Não responde, tente novamente|Brak reakcji, spróbuj ponownie|Нет ответа, повторите попытку|无响应，请重试"},
    {CPL_MSG_CIC_NOT_RESPONDING, "Keine Reaktion|Le CIC ne répond pas|Non risponde|No responde|Reageert niet|Não responde|Brak reakcji|Нет ответа|CIC无响应"},
    {CPL_MSG_CIC_NO_COMMUNICATION, "Kommunikation nicht möglich|Dialogue impossible|Impossibile comunicare|No es posible comunicar|Communicatie lukt niet|Não é possível comunicar|Komunikacja niemożliwa|Невозможно установить связь|无法通信"},
    {CPL_MSG_CIC_THREAD, "Fehler im CIC-Thread|Erreur de tâche CIC|Errore nel thread CIC|Error en el hilo del CIC|Fout in CIC-thread|Erro na thread do CIC|Błąd w wątku CIC|Ошибка в потоке CIC|CIC线程错误"},
    {CPL_MSG_HMI_THREAD, "Fehler im HMI-Thread|Erreur de tâche HMI|Errore nel thread HMI|Error en el hilo de HMI|Fout in HMI-thread|Erro na thread de HMI|Błąd w wątku HMI|Ошибка в потоке HMI|HMI线程错误"},
    {CPL_MSG_WRONG_HMI_THREAD, "Ungültiger HMI-Thread|Tâche HMI incorrecte|Thread HMI sbagliato|Hilo de HMI equivocado|Onjuiste HMI-thread|Thread HMI errada|Niewłaściwy wątek HMI|Недопустимый поток HMI|错误的HMI线程"},
    {CPL_MSG_HMIMAIN_DIFFERENT, "HmiMain ist inkompatibel|HmiMain n'est pas compatible|HmiMain non è compatibile|HmiMain no es compatible|HmiMain is niet compatibel|HmiMain não é compatível|HmiMain jest niezgodny|HmiMain несовместим|HmiMain不兼容"},
    {CPL_MSG_AUDIO_SERVICE_MISSING, "Audiodienst fehlt|Service audio absent|Servizio audio assente|Falta el servicio de audio|Audiodienst ontbreekt|Falta o serviço de áudio|Brak usługi dźwięku|Нет аудиосервиса|缺少音频服务"},
    {CPL_MSG_SERVICE_LAYOUT, "Audiodienst unpassend|Service audio inattendu|Servizio audio non corrispondente|Servicio de audio inesperado|Onverwachte audiodienst|Serviço de áudio inesperado|Nieoczekiwana usługa dźwięku|Несоответствие аудиосервиса|音频服务不匹配"},
    {CPL_MSG_LISTENER_FAILED, "Listener-Fehler|Erreur d'écoute|Errore del gestore eventi|Error del gestor de eventos|Listener werkt niet|Falha do gestor de eventos|Błąd nasłuchu|Сбой слушателя|监听器失败"},
    {CPL_MSG_ACTION_THREAD, "Thread ungültig (Aktion)|Tâche incorrecte (action)|Thread sbagliato (azione)|Hilo equivocado (acción)|Onjuiste thread (actie)|Thread errada (ação)|Niewłaściwy wątek (akcja)|Неверный поток (действие)|线程错误（操作）"},
    {CPL_MSG_CALLBACK_THREAD, "Thread ungültig (Rückruf)|Tâche incorrecte (rappel)|Thread sbagliato (richiamo)|Hilo equivocado (retorno)|Onjuiste thread (terugroep)|Thread errada (retorno)|Niewłaściwy wątek (wywołanie zwrotne)|Неверный поток (обратный вызов)|线程错误（回调）"},
    {CPL_MSG_SOURCE_REFUSED, "Videoquelle verweigert|Source vidéo rejetée|Sorgente video respinta|Fuente de vídeo denegada|Videobron afgewezen|Fonte de vídeo rejeitada|Odmowa źródła wideo|Отказ источника видеосигнала|视频源被拒绝"},
    {CPL_MSG_SOURCE_NO_ANSWER, "Videoquelle antwortet nicht|La source vidéo ne répond pas|La sorgente video non risponde|La fuente de vídeo no responde|Videobron reageert niet|A fonte de vídeo não responde|Źródło wideo milczy|Истекло время ожидания источника видеосигнала|视频源超时"},
    {CPL_MSG_SOURCE_IN_USE, "Videoquelle belegt, bitte andere Quelle wählen|Source vidéo prise, choisissez une autre source|Sorgente video occupata, sceglierne un'altra|Fuente de vídeo ocupada, elija otra fuente|Videobron bezet, kies een andere bron|Fonte de vídeo ocupada, escolha outra fonte|Źródło wideo zajęte, wybierz inne źródło|Источник видеосигнала используется, выберите другой|视频源被占用，请选择其他源"},
    {CPL_MSG_INPUT_FAILED, "Videoeingang fehlgeschlagen|L'entrée vidéo a échoué|Ingresso video non riuscito|Falló la entrada de vídeo|Video-ingang werkt niet|A entrada de vídeo falhou|Wejście wideo zawiodło|Сбой видеовхода|视频输入失败"},
    {CPL_MSG_INPUT_NOT_READY, "Videoeingang noch nicht bereit, bitte wiederholen|Entrée vidéo pas encore prête, réessayez|Ingresso video non ancora pronto, riprovare|Entrada de vídeo aún no lista, vuelva a intentarlo|Video-ingang nog niet klaar, probeer het nog eens|Entrada de vídeo ainda não pronta, tente novamente|Wejście wideo jeszcze niegotowe, spróbuj ponownie|Видеовход не готов, попробуйте снова|视频输入未就绪，请重试"},
    {CPL_MSG_SOURCE_LATE, "Videoquelle zu spät, bitte wiederholen|Source vidéo trop lente, réessayez|Sorgente video in ritardo, riprovare|La fuente de vídeo tardó, vuelva a intentarlo|Videobron te laat, probeer het nog eens|Fonte de vídeo atrasada, tente novamente|Źródło wideo za późno, spróbuj ponownie|Видеоисточник отвечает с задержкой, повторите|视频源延迟，请重试"},
    {CPL_MSG_DISC_PLAYING, "Disc wird abgespielt, bitte andere Quelle wählen|Disque en cours, choisissez une autre source|Disco in riproduzione, scegliere un'altra sorgente|Se reproduce un disco, elija otra fuente|Er speelt een disc, kies een andere bron|Disco a reproduzir, escolha outra fonte|Gra płyta, wybierz inne źródło|Воспроизводится диск, выберите другой источник|正在播放光盘，请选择其他源"},
    {CPL_MSG_CIC_SLOW, "CIC zu langsam, bitte wiederholen|CIC trop lent, réessayez|CIC troppo lento, riprovare|CIC demasiado lento, vuelva a intentarlo|CIC te traag, probeer het nog eens|CIC demasiado lento, tente novamente|CIC za wolny, spróbuj ponownie|Медленный отклик CIC, повторите попытку|CIC响应慢，请重试"},
    {CPL_MSG_OPERATION_FAILED, "Aktion fehlgeschlagen|L'opération a échoué|Operazione fallita|Falló la operación|Handeling mislukt|Operação falhada|Operacja się nie powiodła|Сбой выполнения операции|操作失败"},
    /* video helper and picture */
    {CPL_MSG_LIVE_START_FAILED, "Video-Hilfsprogramm fehlgeschlagen|Échec du programme vidéo|Programma video non riuscito|Falló el programa de vídeo|Videoprogramma mislukt|Falha do programa de vídeo|Błąd programu wideo|Ошибка вспомогательного видеомодуля|视频辅助程序失败"},
    {CPL_MSG_LIVE_ENDED, "Video-Hilfsprogramm beendet|Programme vidéo terminé|Programma video terminato|Programa de vídeo terminado|Videoprogramma gestopt|Programa de vídeo terminado|Program wideo zakończył pracę|Вспомогательный видеомодуль остановлен|视频辅助程序已结束"},
    {CPL_MSG_LIVE_OTHER, "Video wird schon genutzt|Vidéo déjà utilisée|Video già in uso|Vídeo ya en uso|Video al in gebruik|Vídeo já em uso|Wideo jest zajęte|Видеоканал используется|视频已被占用"},
    {CPL_MSG_LAYER_BUSY, "Videoebene ist belegt|Plan vidéo occupé|Livello video impegnato|Capa de vídeo en uso|Videolaag in gebruik|Camada de vídeo em uso|Warstwa wideo w użyciu|Слой видеоканала занят|视频层占用中"},
    {CPL_MSG_PIC_NO_ROUTE, "Kein Bild: DSP-Route fehlt|Aucune image : route DSP absente|Niente immagine: manca il percorso DSP|Sin imagen: falta la ruta DSP|Geen beeld: DSP-route ontbreekt|Sem imagem: falta a rota DSP|Brak obrazu: nie ma trasy DSP|Нет изображения: отсутствует маршрут DSP|无画面：缺少DSP路由"},
    {CPL_MSG_PIC_NO_LAYERMGR, "Kein Bild: Ebenenverwaltung fehlt|Aucune image : gestionnaire de plans absent|Niente immagine: manca il gestore dei livelli|Sin imagen: falta el gestor de capas|Geen beeld: laagbeheer ontbreekt|Sem imagem: falta o gestor de camadas|Brak obrazu: nie ma menedżera warstw|Нет изображения: отсутствует менеджер слоёв|无画面：缺少图层管理器"},
    {CPL_MSG_PIC_SETUP_FAILED, "Kein Bild: Einrichtung fehlgeschlagen|Aucune image : configuration en échec|Niente immagine: configurazione non riuscita|Sin imagen: falló la configuración|Geen beeld: instellen lukte niet|Sem imagem: a configuração falhou|Brak obrazu: konfiguracja nieudana|Нет изображения: сбой настройки|无画面：设置失败"},
    {CPL_MSG_PIC_LAYER_REFUSED, "Kein Bild: Ebene verweigert|Aucune image : plan rejeté|Niente immagine: livello respinto|Sin imagen: capa denegada|Geen beeld: laag afgewezen|Sem imagem: camada rejeitada|Brak obrazu: odmowa warstwy|Нет изображения: слой отклонён|无画面：图层被拒绝"},
    {CPL_MSG_PIC_TIMEOUT, "Kein Bild: Zeit abgelaufen|Aucune image : délai écoulé|Niente immagine: tempo scaduto|Sin imagen: se agotó el tiempo|Geen beeld: tijd verstreken|Sem imagem: tempo excedido|Brak obrazu: przekroczono czas|Нет изображения: истекло время ожидания|无画面：超时"},
    {CPL_MSG_PIC_LOST, "Bild verloren gegangen|Image interrompue|Immagine interrotta|Se perdió la imagen|Beeld weggevallen|A imagem perdeu-se|Obraz utracony|Потерян видеосигнал|画面丢失"},
    {CPL_MSG_PIC_NONE, "Bild fehlt|Pas d'affichage|Niente immagine|No hay imagen|Beeld ontbreekt|Não há imagem|Nie ma obrazu|Нет картинки|无画面"},
    /* display steps */
    {CPL_MSG_PLAYER_STOPPED, "Angehalten|Arrêté|Interrotto|Detenido|Gestopt|Parado|Zatrzymano|Остановлено|已停止"},
    {CPL_MSG_PLAYER_ERROR, "Wegen Fehler angehalten|Arrêt sur erreur|Interrotto per errore|Detenido por un error|Gestopt door fout|Parado por erro|Zatrzymano z błędem|Остановлено (ошибка)|已停止（错误）"},
    {CPL_MSG_PLAYER_STOPPING, "Wird angehalten...|Arrêt en cours...|Interruzione...|Deteniendo...|Bezig met stoppen...|A parar...|Zatrzymuję...|Остановка...|正在停止..."},
    {CPL_MSG_PLAYER_PREPARING, "Wird vorbereitet...|Préparation en cours...|Preparazione in corso...|Preparando...|Bezig met voorbereiden...|A preparar...|Przygotowuję...|Подготовка...|正在准备..."},
    {CPL_MSG_PLAYER_AUDIO, "Ton wird verbunden...|Connexion du son...|Collegamento audio...|Conectando el sonido...|Geluid koppelen...|A ligar o som...|Łączę dźwięk...|Подключение аудио...|正在连接音频..."},
    {CPL_MSG_PLAYER_PICTURE, "Bild wird aufgebaut...|Préparation de l'affichage...|Preparo l'immagine...|Preparando la imagen...|Beeld wordt opgebouwd...|A preparar o ecrã...|Przygotowuję obraz...|Подготовка изображения...|正在准备画面..."},
    {CPL_MSG_PLAYER_WAIT, "Warte auf das CIC...|En attente du CIC...|Attendo il CIC...|Esperando respuesta del CIC...|Wacht op de CIC...|À espera da resposta do CIC...|Czekam na CIC...|Ожидание CIC...|正在等待CIC..."},
    {CPL_MSG_PLAYER_UNKNOWN, "Player unbekannt|Lecteur non reconnu|Lettore sconosciuto|Reproductor no reconocido|Speler onbekend|Leitor não reconhecido|Odtwarzacz nieznany|Неизвестный проигрыватель|未知播放器"},
    {CPL_MSG_PLAYER_STILL_CLOSING, "Schließt noch, bitte wiederholen|Fermeture pas terminée, réessayez|Ancora in chiusura, riprovare|Aún se está cerrando, vuelva a intentarlo|Nog bezig met sluiten, probeer het nog eens|Ainda a encerrar, tente novamente|Jeszcze się zamyka, spróbuj ponownie|Всё ещё закрывается, попробуйте снова|仍在关闭，请重试"},
    {CPL_MSG_PLAYER_CLOSE_PENDING, "Schließen ausstehend|Fermeture prévue|Chiusura in attesa|Cierre en espera|Sluiten in afwachting|Encerramento pendente|Oczekuje na zamknięcie|Ожидается закрытие|关闭等待中"},
    {CPL_MSG_PLAYER_CLOSE_UNCONFIRMED, "Schließen unbestätigt, bitte wiederholen|Fermeture sans confirmation, réessayez|Chiusura non confermata, riprovare|Cierre sin confirmar, vuelva a intentarlo|Sluiten niet bevestigd, probeer het nog eens|Encerramento não confirmado, tente novamente|Brak potwierdzenia zamknięcia, spróbuj ponownie|Закрытие не подтверждено, попробуйте снова|关闭未确认，请重试"},
    {CPL_MSG_PLAYER_CLOSE_REFUSED, "Schließen verweigert, bitte wiederholen|Fermeture rejetée, réessayez|Chiusura respinta, riprovare|Cierre denegado, vuelva a intentarlo|Sluiten afgewezen, probeer het nog eens|Encerramento recusado, tente novamente|Odmowa zamknięcia, spróbuj ponownie|Закрытие отклонено, попробуйте снова|关闭被拒绝，请重试"},
    {CPL_MSG_PLAYER_CONFIRM_TIMEOUT, "CIC antwortet nicht rechtzeitig|Le CIC ne répond pas à temps|Il CIC non risponde in tempo|El CIC tardó demasiado|CIC reageert te laat|O CIC demorou demasiado|CIC odpowiada zbyt długo|Истекло время ожидания CIC|CIC超时"},
    {CPL_MSG_PLAYER_HELPER_ERROR, "Fehler im Player|Erreur de lecture|Errore del lettore|Error de reproducción|Fout in speler|Erro de reprodução|Błąd odtwarzania|Ошибка проигрывателя|播放器错误"},
    {CPL_MSG_PLAYER_PREPARE_TIMEOUT, "Video antwortet nicht|La vidéo ne répond pas|Il video non risponde|El vídeo no responde|Video reageert niet|O vídeo não responde|Wideo nie reaguje|Истекло время ожидания видеосигнала|视频超时"},
    /* notes after the status */
    {CPL_MSG_NOTE_NO_CAMERA_GUARD, "Ohne Kameraschutz|Protection caméra absente|Senza protezione telecamera|Sin protección de la cámara|Camerabewaking ontbreekt|Sem proteção de câmara|Bez ochrony kamery|Отсутствует блокировка камеры заднего вида|无摄像头防护"},
    {CPL_MSG_NOTE_MIC_REFUSED, "Mikrofon verweigert|Micro rejeté|Microfono respinto|Micrófono denegado|Microfoon afgewezen|Microfone rejeitado|Odmowa mikrofonu|Отказ в доступе к микрофону|麦克风被拒绝"},
    {CPL_MSG_NOTE_SOUND_LOST, "Kein Ton mehr, CarPlay erneut öffnen|Son coupé, rouvrez CarPlay|Audio perso, riaprire CarPlay|Se perdió el sonido, vuelva a abrir CarPlay|Geluid weggevallen, open CarPlay opnieuw|Som perdido, volte a abrir o CarPlay|Zanik dźwięku, otwórz CarPlay ponownie|Звук потерян, перезапустите CarPlay|声音丢失，请重新打开CarPlay"},
    {CPL_MSG_NOTE_DECODER_NO_START, "Kein Ton: Decoder startet nicht|Pas de son : le décodeur n'a pas démarré|Niente audio: il decodificatore non si è avviato|Sin sonido: el decodificador no se inició|Geen geluid: decoder start niet|Sem som: o descodificador não arrancou|Brak dźwięku: dekoder się nie uruchomił|Звук отсутствует: не удалось запустить аудиодекодер|无声音：解码器未启动"},
    {CPL_MSG_NOTE_DECODER_FAILED, "Kein Ton: Decoder ausgefallen|Pas de son : panne du décodeur|Niente audio: errore del decodificatore|Sin sonido: error del decodificador|Geen geluid: decoder faalt|Sem som: erro do descodificador|Brak dźwięku: awaria dekodera|Звук отсутствует: ошибка аудиодекодера|无声音：解码器故障"},
    /* the iPhone */
    {CPL_MSG_STATE_WAITING, "iPhone wird erwartet|iPhone attendu|Aspetto l'iPhone|Esperando un iPhone|iPhone wordt verwacht|Aguarda-se o iPhone|Oczekuję iPhone'a|Ожидание iPhone|正在等待iPhone"},
    {CPL_MSG_STATE_CONNECTED, "iPhone ist verbunden|iPhone relié|iPhone connesso|El iPhone está conectado|iPhone gekoppeld|O iPhone está ligado|iPhone podłączony|iPhone подключён|iPhone已连接"},
    {CPL_MSG_STATE_VERIFIED, "iPhone überprüft|iPhone authentifié|iPhone autenticato|iPhone autenticado|iPhone gecontroleerd|iPhone autenticado|iPhone uwierzytelniony|iPhone подтверждён|iPhone已验证"},
    {CPL_MSG_STATE_SETTING_UP, "Wird eingerichtet...|Mise en place...|Impostazione...|Preparando la conexión...|Bezig met instellen...|Em configuração...|Konfiguruję...|Настройка...|正在设置..."},
    {CPL_MSG_STATE_RUNNING, "CarPlay ist aktiv|CarPlay en marche|CarPlay in funzione|CarPlay en funcionamiento|CarPlay is actief|CarPlay em funcionamento|CarPlay aktywne|CarPlay запущен|CarPlay运行中"},
    {CPL_MSG_STATE_DISCONNECTED, "iPhone ist getrennt|iPhone débranché|iPhone disconnesso|El iPhone se desconectó|iPhone ontkoppeld|O iPhone desligou-se|iPhone odłączony|iPhone отключён|iPhone已断开"},
    {CPL_MSG_USB_RESTARTING, "USB wird neu gestartet...|Relance de l'USB...|Riavvio dell'USB...|Reiniciando el USB...|USB wordt herstart...|Reinício do USB...|Restartowanie USB...|Перезапуск USB...|USB重启中"},
    {CPL_MSG_NO_IPHONE, "Kein iPhone gefunden|Aucun iPhone trouvé|iPhone non trovato|No hay iPhone|Geen iPhone gevonden|Nenhum iPhone|Nie znaleziono iPhone'a|iPhone не обнаружен|未检测到iPhone"},
    {CPL_MSG_PAIRING_START, "iPhone wird gekoppelt...|Jumelage de l'iPhone...|Abbinamento iPhone...|Emparejando iPhone...|iPhone wordt gekoppeld...|A emparelhar o iPhone...|Parowanie iPhone'a...|Подключение iPhone…|正在配对iPhone..."},
    {CPL_MSG_PAIRING_UNLOCK, "iPhone entsperren|Déverrouillez l'iPhone|Sblocca l'iPhone|Desbloquea el iPhone|Ontgrendel de iPhone|Desbloqueie o iPhone|Odblokuj iPhone'a|Разблокируйте iPhone|解锁iPhone"},
    {CPL_MSG_PAIRING_TRUST, "Auf iPhone Vertrauen tippen|Touchez Faire confiance sur l'iPhone|Tocca Autorizza su iPhone|Pulsa Confiar en el iPhone|Tik Vertrouw op de iPhone|Toque em Confiar no iPhone|Stuknij Zaufaj na iPhonie|Нажмите Доверять на iPhone|在iPhone上点“信任”"},
    {CPL_MSG_MFI_MISSING, "Ungültiges Zertifikat|Certificat non valide|Certificato non valido|Certificado no válido|Ongeldig certificaat|Certificado inválido|Nieprawidłowy certyfikat|Недействительный сертификат|证书无效"},
    {CPL_MSG_AIRPLAY_ERROR, "Fehler bei der Verbindung|Échec de connexion|Errore nella connessione|Fallo de conexión|Fout bij verbinden|Falha na ligação|Błąd łączenia|Ошибка соединения|连接错误"},
    {CPL_MSG_IPHONE_NO_CONNECT, "iPhone hat sich nicht verbunden|L'iPhone ne s'est pas connecté|L'iPhone non si è collegato|El iPhone no se ha conectado|iPhone maakte geen verbinding|O iPhone não se ligou|iPhone nie nawiązał połączenia|Не удалось подключить iPhone|iPhone未连接"},
    {CPL_MSG_SESSION_ENDED, "Verbindung beendet|Session close|Sessione chiusa|La sesión terminó|Sessie afgelopen|Sessão encerrada|Koniec sesji|Сессия завершена|会话结束"},
    {CPL_MSG_WL_STARTING, "Drahtlos-Modus startet...|Activation du sans-fil...|Avvio della modalità senza fili...|Activando el modo inalámbrico...|Draadloos wordt gestart...|A ativar o modo sem fios...|Włączam tryb bezprzewodowy...|Запуск беспроводного подключения...|正在启动无线..."},
    {CPL_MSG_WL_USB_ERROR, "USB-Fehler (drahtlos)|Erreur USB (sans fil)|Errore USB (senza fili)|Error de USB (inalámbrico)|USB-fout (draadloos)|Erro de USB (sem fios)|Błąd USB (bezprzewodowo)|Ошибка беспроводного USB-адаптера|无线USB错误"},
    {CPL_MSG_WL_START_ERROR, "Fehler im Drahtlos-Modus|Erreur du sans-fil|Errore della modalità senza fili|Error del modo inalámbrico|Fout bij draadloos|Erro do modo sem fios|Błąd trybu bezprzewodowego|Ошибка беспроводного подключения|无线错误"},
    {CPL_MSG_WL_WAITING, "Warte auf das iPhone...|En attente de l'iPhone...|Aspetto l'iPhone...|Esperando al iPhone...|Wachten op de iPhone...|A aguardar o iPhone...|Czekam na iPhone'a...|Ожидание iPhone...|正在等待iPhone..."},
    {CPL_MSG_WL_BT_CONNECTED, "Bluetooth ist verbunden|Bluetooth relié|Bluetooth connesso|Bluetooth enlazado|Bluetooth gekoppeld|Ligação Bluetooth feita|Bluetooth podłączony|Bluetooth подключён|蓝牙已连接"},
    {CPL_MSG_WL_JOINED, "iPhone ist im WLAN|iPhone connecté au Wi-Fi|iPhone connesso al Wi-Fi|iPhone conectado al Wi-Fi|iPhone zit op de wifi|iPhone ligado ao Wi-Fi|iPhone dołączył do Wi-Fi|iPhone подключён к Wi-Fi|iPhone已加入Wi-Fi"},
    {CPL_MSG_WL_HAS_ADDRESS, "CarPlay wird gesucht...|À la recherche de CarPlay...|Cerco CarPlay...|Localizando CarPlay...|Zoeken naar CarPlay...|À procura do CarPlay...|Szukam CarPlay...|Поиск CarPlay...|正在查找CarPlay..."},
    {CPL_MSG_WL_NOT_STARTED, "CarPlay ist nicht gestartet|CarPlay ne s'est pas lancé|CarPlay non è partito|CarPlay no arrancó|CarPlay is niet gestart|O CarPlay não arrancou|CarPlay nie wystartował|Не удалось запустить CarPlay|CarPlay未启动"},
    {CPL_MSG_WL_ASKING, "CarPlay auf dem iPhone wird gestartet...|Lancement de CarPlay sur l'iPhone...|Avvio CarPlay sull'iPhone...|Abriendo CarPlay en el iPhone...|CarPlay op de iPhone wordt gestart...|A abrir o CarPlay no iPhone...|Uruchamiam CarPlay na iPhonie...|Запуск CarPlay на iPhone...|正在iPhone上启动CarPlay..."},
    /* why a session ended */
    {CPL_MSG_RESULT_NO_DSP_ROUTE, "DSP-Route fehlt|Route DSP absente|Percorso DSP assente|Falta la ruta DSP|DSP-route ontbreekt|Falta a rota DSP|Nie ma trasy DSP|Отсутствует путь через DSP|无DSP路由"},
    {CPL_MSG_RESULT_WL_DONGLE, "WLAN-Adapter ausgefallen|Adaptateur Wi-Fi en panne|Adattatore Wi-Fi guasto|Adaptador Wi-Fi averiado|Wifi-adapter werkt niet|Adaptador Wi-Fi avariado|Awaria adaptera Wi-Fi|Сбой Wi-Fi-адаптера|Wi-Fi适配器故障"},
    {CPL_MSG_RESULT_WL_UNPLUGGED, "WLAN-Adapter abgezogen|Adaptateur Wi-Fi débranché|Adattatore Wi-Fi scollegato|Adaptador Wi-Fi desconectado|Wifi-adapter losgekoppeld|Adaptador Wi-Fi desligado|Odłączono adapter Wi-Fi|Адаптер Wi-Fi отключён|Wi-Fi适配器已拔出"},
    {CPL_MSG_RESULT_WL_BT, "Bluetooth-USB ausgefallen|Bluetooth USB en panne|Bluetooth USB guasto|Bluetooth USB averiado|Bluetooth-USB werkt niet|Bluetooth USB avariado|Awaria Bluetooth USB|Сбой USB-адаптера Bluetooth|蓝牙USB故障"},
    {CPL_MSG_RESULT_WL_FAILED, "Drahtlos fehlgeschlagen: %s|Échec du sans-fil : %s|Modalità senza fili non riuscita: %s|Falló el modo inalámbrico: %s|Draadloos lukte niet: %s|O modo sem fios falhou: %s|Błąd połączenia bezprzewodowego: %s|Сбой беспроводного подключения: %s|无线失败：%s"},
    {CPL_MSG_RESULT_NO_IPHONE, "Kein iPhone mit CarPlay gefunden|Pas d'iPhone en mode CarPlay|Nessun iPhone trovato in modalità CarPlay|No hay ningún iPhone en modo CarPlay|Geen iPhone gevonden in CarPlay-modus|Nenhum iPhone encontrado em modo CarPlay|Nie znaleziono iPhone'a w trybie CarPlay|Не обнаружен iPhone в режиме CarPlay|CarPlay模式下未检测到iPhone"},
    {CPL_MSG_RESULT_PAIRING_DENIED, "Kopplung vom Nutzer abgelehnt|Jumelage refusé par l'utilisateur|Abbinamento rifiutato dall'utente|Emparejamiento rechazado por el usuario|Koppelen geweigerd door gebruiker|Emparelhamento recusado pelo utilizador|Użytkownik odrzucił parowanie|Пользователь отклонил сопряжение|用户拒绝了配对"},
    {CPL_MSG_RESULT_NO_AIRPLAY_WL, "iPhone hat sich nicht verbunden (WLAN)|L'iPhone ne s'est pas connecté (Wi-Fi)|L'iPhone non si è collegato (Wi-Fi)|El iPhone no se ha conectado (Wi-Fi)|iPhone maakte geen verbinding (wifi)|O iPhone não se ligou (Wi-Fi)|iPhone nie nawiązał połączenia (Wi-Fi)|Не удалось подключить iPhone по Wi-Fi|iPhone未连接（Wi-Fi）"},
    {CPL_MSG_RESULT_NO_AIRPLAY_USB, "iPhone hat sich nicht verbunden (USB)|L'iPhone ne s'est pas connecté (USB)|L'iPhone non si è collegato (USB)|El iPhone no se ha conectado (USB)|iPhone maakte geen verbinding (USB)|O iPhone não se ligou (USB)|iPhone nie nawiązał połączenia (USB)|Не удалось подключить iPhone по USB|iPhone未连接（USB）"},
};

/* Group 3, only in libcicplay.so: the settings page (the Settings button). Laid out like group 1: a line per
 * language (en de fr it es nl pt pl ru zh-Hans), CPL_S_WORDS words on each, in CPL_S_* order, separated by '|'. */
enum {
    CPL_S_LOGS, CPL_S_AUTO, CPL_S_POPUPS, CPL_S_NOT_SAVED, CPL_S_CRASH, CPL_S_NO_HMI, CPL_S_NO_USB, CPL_S_PAUSE, CPL_S_WORDS
};
static const char kCplSetWords[] =
    CPL_MSG_S_LOGS "|" CPL_MSG_S_AUTO "|" CPL_MSG_S_POPUPS "|" CPL_MSG_S_NOT_SAVED "|"
    CPL_MSG_AUTO_CRASH "|" CPL_MSG_AUTO_NO_HMI "|" CPL_MSG_AUTO_NO_USB "|" CPL_MSG_AUTO_PAUSE "\n"   /* en */
    "Protokolle|Autostart|CIC-Meldungen|Nicht gespeichert|Absturz|HMI fehlt|USB fehlt|Pause\n"   /* de */
    "Journaux|Ouverture auto|Messages CIC|Non enregistré|plantage|HMI absent|USB absent|pause\n"   /* fr */
    "Registri|Avvio automatico|Messaggi CIC|Non salvato|errore|HMI assente|USB assente|pausa\n"   /* it */
    "Registros|Autoinicio|Mensajes CIC|No guardado|bloqueo|HMI ausente|USB ausente|pausa\n"   /* es */
    "Logbestanden|Auto-openen|CIC-meldingen|Niet opgeslagen|crash|HMI ontbreekt|USB ontbreekt|pauze\n"   /* nl */
    "Registos|Início auto|Mensagens CIC|Não guardado|falha|HMI ausente|USB ausente|pausa\n"   /* pt */
    "Logi|Autostart|Komunikaty CIC|Nie zapisano|awaria|brak HMI|brak USB|pauza\n"   /* pl */
    "Логи|Автооткрытие|Сообщения CIC|Не сохранено|сбой|нет HMI|нет USB|пауза\n"   /* ru */
    "日志|自动启动|CIC消息|未保存|崩溃|无HMI|无USB|暂停\n";   /* zh-Hans */

/* Appends settings word (CPL_S_*) in lang to out (at most cap - 1 bytes in all); returns the new length. */
static unsigned cpl_set_put(char *out, unsigned len, unsigned cap, int word, int lang) {
    const char *s = kCplSetWords;
    int skip = (lang > CPL_LANG_EN && lang < CPL_LANGS ? lang : CPL_LANG_EN) * CPL_S_WORDS + word;
    for (; skip > 0 && *s; ++s)
        if (*s == '|' || *s == '\n') --skip;
    while (*s && *s != '|' && *s != '\n' && len + 1 < cap) out[len++] = *s++;
    return len;
}

/* The row whose English is en, or 0. */
static const struct cpl_tr *cpl_tr_row(const struct cpl_tr *rows, unsigned count, const char *en) {
    for (const struct cpl_tr *r = rows; r < rows + count; ++r) {
        const char *a = r->en, *b = en;
        while (*a && *a == *b) { ++a; ++b; }
        if (!*a && !*b) return r;
    }
    return 0;
}

/* Appends row's text in lang to out (at most cap - 1 bytes in all); returns the new length. */
static unsigned cpl_tr_put(char *out, unsigned len, unsigned cap, const struct cpl_tr *row, int lang) {
    const char *s = row->en;
    char stop = 0;
    if (lang > CPL_LANG_EN && lang < CPL_LANGS) {
        s = row->tr;
        for (int skip = lang - 1; skip > 0 && *s; ++s)
            if (*s == '|') --skip;
        stop = '|';
    }
    while (*s && *s != stop && len + 1 < cap) out[len++] = *s++;
    return len;
}

#endif

#endif
