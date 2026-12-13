// =====================================================================
//   ANUNTURI NIBIRU - aici adaugi / modifici sponsori, artisti, influenceri
// =====================================================================
#pragma once
#include <stdint.h>

// ---------------- TIMPI (demo) ----------------
// Ordinea: RECLAMA SPONSOR (10 s) -> 10 s -> artist sau influencer -> 10 s -> RECLAMA SPONSOR ...
const uint32_t START_AUTO_SEC = 20;     // ecranul de bun venit trece singur la harta dupa atatea secunde
const uint32_t DEMO_START_SEC = 120;    // primul anunt, la atatea secunde dupa ce apare harta
const uint32_t SPONSOR_TIMP_SEC = 10;   // cat sta pe ecran reclama unui sponsor (ecran intreg)
const uint32_t SKIP_DUPA_SEC = 5;       // dupa cate secunde se poate apasa "Skip" la reclama
const uint32_t SPONSOR_PAUZA_SEC = 110; // pauza dintre doua reclame; la jumatatea ei vine artistul/influencerul
const uint32_t NOTIF_TIMP_SEC = 3;      // cat sta notificarea unui artist/influencer
const uint32_t BALON_TIMP_SEC = 60;     // dupa cate secunde zboara un balon neatins (0 = ramane pana il atingi)
const bool DEMO_REPETA = true;          // dupa ultimul anunt o ia de la capat

// ---------------- TIPURI ----------------
enum Tip : uint8_t
{
  SPONSOR,
  ARTIST,
  INFLUENCER,
  TELEFON
};
enum Balon : uint8_t
{
  BALON_ROZ,
  BALON_ALBASTRU,
  BALON_VERDE,
  FARA_BALON
};

struct StilTip
{
  const char *eticheta; // pe pagina de detalii
  uint32_t culoare;     // 0xRRGGBB
  Balon balon;          // culoarea balonului
};

const StilTip STILURI[] = {
    /* SPONSOR    */ {"SPONSOR", 0x3C8CFF, BALON_ALBASTRU},
    /* ARTIST     */ {"ARTIST", 0xFF50AA, BALON_ROZ},
    /* INFLUENCER */ {"INFLUENCER", 0x3CD278, BALON_VERDE},
    /* TELEFON    */ {"MESAJ", 0x00DCFF, FARA_BALON},
};

// ---------------- RECLAMELE SPONSORILOR (ecran intreg) ----------------
enum Animatie : uint8_t
{
  ANIM_BULE,        // bule care urca + val alb + doza (Coca-Cola)
  ANIM_CONTACTLESS, // card care intra + unde contactless + dungi tricolore (BT)
  ANIM_COLETE,      // colete care cad intr-un easybox + cronometru (eMAG)
};

struct EcranSponsor
{
  const char *marca;   // numele mare (max. ~9 caractere)
  const char *titlu;   // fraza mare                  (max. ~19 caractere)
  const char *info;    // rand mic                    (max. ~30 caractere)
  const char *oferta;  // eticheta evidentiata        (max. ~26 caractere)
  uint32_t fundalSus;  // culoarea de sus a fundalului
  uint32_t fundalJos;  // culoarea de jos a fundalului
  uint32_t accent;     // a doua culoare a marcii (eticheta, butonul Detalii)
  uint32_t textAccent; // culoarea textului pe accent
  Animatie animatie;
};

const EcranSponsor ECRAN_COCA_COLA = {
    "Coca-Cola", "REFRESH PARTY", "Coca-Cola Corner (Q) - NIBIRU", "Coca-Cola rece GRATUIT",
    0xF40009, 0x8A000C, 0xFFFFFF, 0xC8001A, ANIM_BULE};

const EcranSponsor ECRAN_BT = {
    "BT", "Plata contactless", "Card sau BT Pay, la orice bar", "Fara cozi la bar",
    0x1450B4, 0x061C4D, 0xFFD200, 0x0B2A6B, ANIM_CONTACTLESS};

const EcranSponsor ECRAN_EMAG = {
    "eMAG", "Livrare la festival", "easybox langa Scena B", "Ridici coletul in 2 minute",
    0x0A6AE0, 0x02307A, 0xE8202A, 0xFFFFFF, ANIM_COLETE};

// ---------------- ANUNTURI ----------------
// Unde apare fiecare text:
//   NOTIFICAREA:  titluNotif (alb, mare) / subtitluNotif (colorat) / textNotif (mic)
//   PAGINA:       titlu (mare) / descriere (O fraza, 3 randuri) / unde / cand (din notificare) sau acum (din balon)
//   ecran = &ECRAN_... -> reclama pe tot ecranul (sponsori); nullptr -> notificare de sus
// Textele de pe paginile de detalii sunt luate din informatii reale (NIBIRU Costinesti 2026, presa, site-urile firmelor).
struct Anunt
{
  Tip tip;
  const char *titluNotif;    // max. ~15 caractere
  const char *subtitluNotif; // max. ~18 caractere
  const char *textNotif;     // max. ~23 caractere
  const char *titlu;         // max. ~16 caractere
  const char *descriere;     // max. ~72 caractere (o fraza, 3 randuri)
  const char *unde;          // max. ~22 caractere (daca e mai lung, defileaza)
  const char *cand;          // max. ~22 caractere - inainte sa inceapa
  const char *acum;          // max. ~22 caractere - dupa ce a inceput (cand intri de pe balon)
  int16_t x, y;              // locatia pe harta, in pixeli (x: 0-239, y: 0-319)
  const EcranSponsor *ecran; // reclama pe tot ecranul (doar sponsori); nullptr = notificare normala
};

// Ca sa adaugi un anunt: copiaza un bloc { ... }, schimba textele si locatia.
// Balonul apare deasupra punctului (x, y); lasa ~45 px intre locatii ca sa nu se suprapuna.
// Sponsorii vin in ordinea din lista; intre doua reclame vine, pe rand, cate un artist / influencer.
const Anunt ANUNTURI[] = {
    {SPONSOR,
     "Coca-Cola Corner", "Deschis acum", "Bauturi reci + DJ",
     "COCA-COLA",
     "Coca-Cola se produce in Romania din 1991; azi, la Ploiesti si Timisoara.",
     "Coca-Cola Corner (Q)", "Zilnic 16:00 - 02:00", "Deschis acum",
     31, 177, &ECRAN_COCA_COLA},

    {SPONSOR,
     "BT Lounge", "Deschis acum", "Plata cu card sau BT Pay",
     "BT LOUNGE",
     "BT e cea mai mare banca din Romania; platesti cu cardul sau cu BT Pay.",
     "BT Lounge (F)", "Zilnic 16:00 - 03:00", "Deschis acum",
     67, 115, &ECRAN_BT},

    {SPONSOR,
     "eMAG easybox", "Activ toata ziua", "Comanzi si ridici aici",
     "EMAG EASYBOX",
     "Reteaua easybox din grupul eMAG are peste 6.000 de lockere in Romania.",
     "easybox Scena B", "Non-stop", "Deschis acum",
     181, 132, &ECRAN_EMAG},

    {ARTIST,
     "Black Coffee", "Joi, 23 iulie", "Deschide Nebula X 2026",
     "BLACK COFFEE",
     "Castigator al unui Grammy, DJ-ul sud-african deschide Nebula X 2026.",
     "NIBIRU Arena (A)", "Joi, 23 iulie 2026", "Canta acum pe Arena",
     115, 261, nullptr},

    {INFLUENCER,
     "Selly", "Fondatorul NIBIRU", "Meet & greet in Zona V",
     "SELLY",
     "Selly a co-fondat festivalul Beach, Please! si a creat statiunea NIBIRU.",
     "Zona V", "Azi 19:00 - 19:45", "E aici acum - vino!",
     136, 194, nullptr},
};
const uint8_t NR_ANUNTURI = sizeof(ANUNTURI) / sizeof(ANUNTURI[0]);

// ---------------- SOS ----------------
// Colturile hartii in coordonate GPS reale (NIBIRU, intre Costinesti si Tuzla - dupa OpenStreetMap).
// Sus = nord, dreapta = Marea Neagra. Locatia SOS se alege la intamplare in zona festivalului.
const double HARTA_LAT_SUS = 43.9669, HARTA_LAT_JOS = 43.9617; // marginea de sus / de jos a hartii
const double HARTA_LON_ST = 28.6387, HARTA_LON_DR = 28.6491;   // marginea din stanga / dreapta

struct Reper
{
  const char *nume;
  int16_t x, y;
}; // puncte cunoscute de pe harta
const Reper REPERE[] = {
    {"Scena Principala A", 115, 261},
    {"Scena B", 181, 132},
    {"Scena C", 33, 140},
    {"Scena D", 150, 215},
    {"Zona V", 136, 194},
    {"Zona Planete", 55, 225},
    {"Acces Camping", 25, 82},
    {"Acces principal", 198, 283},
    {"Coca-Cola Corner (Q)", 31, 177},
    {"BT Lounge (F)", 67, 115},
};
const uint8_t NR_REPERE = sizeof(REPERE) / sizeof(REPERE[0]);
