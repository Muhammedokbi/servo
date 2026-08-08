 // el kumandası çalışıyor.
 // wifi ile adc2 çakıştığından el kumandası kullanıldığında wifi kapatılıyor (ESP-NOW manuel modda calismaz).
 // elektronik diferansiyel tamam. min motor hızının ayarlanması lazım. düşü hızlarda iç motoru durduruyor.
 // nextion LCD eklentisi
 // suruş komutları artik WiFi/TCP degil, ESP-NOW ile servo karttan geliyor.

 /*
 *  double_ackerman çalışan ilk kod. arka tekerlek ortalama yazılacak
 *  ön ve arka senkronu sağlanacak
 *
 * seri pert otonom sürüş komutları
 * 0-200 ön direksiyon komut
 * 100 ön direksiyon orta
 *
 * 201-401 arka direksiyon komut
 * 300 arka direksiyon orta
 *
 * 500-755 ileri hız
 * 500 dur
 * 800-950 geri hız
 * 800 dur
 *
 * 1000-1200 double ackerman
 * 1201-1401 ters double ackerman
 *
 * 1500-1755 Diferansiyel ileri hız
 * 1500 dur
 * 1800-1950 Diferansiyel geri hız
 * 1800 dur
 * 2000 gömülü engel sensör pasif
 * 2001 gömülü engel sensör aktif
 */

#include <WiFi.h> // ESP-NOW icin WiFi.mode(WIFI_STA) gerekiyor
#include <EEPROM.h>
#include <esp_now.h>

#include "EasyNextionLibrary.h"
EasyNex nextion(Serial2);

#define RXD2 16
#define TXD2 17

#define RXD1 3
#define TXD1 1

#define ums_start 35
#define ums_stop 34

#define on_direksiyon_kumanda_pin 4
#define arka_direksiyon_kumanda_pin 12
#define hiz_kumanda_pin 15
#define otonom_manuel_buton_pin 22
#define reset_led_pin 21
#define Led 2
//4095-2600 geri, 2400-0 ileri
//ön arka 0 sol, 4095 sağ

#define direksiyon_konum_pot_on 39    // ön direksiyon_konum pot pini  / input
#define direksiyon_konum_pot_arka 36  // arka direksiyon_konum pot pini  / input

#define direksiyon_on_sag_pwm 32  // direksiyon_sag_pwm pini  / output  32
#define direksiyon_on_sol_pwm 33  // direksiyon_sol_pwm pini  / output  33

#define direksiyon_arka_sag_pwm 27  // sol_arka_motor_ileri_pwm pini  / output  14
#define direksiyon_arka_sol_pwm 14  // sol_arka_motor_geri_pwm pini  / output  27

#define ileri_geri_role 13  // arka_motorlar_ileri_geri_röle pini  / output  12
//#define sag_motor_geri_pwm   13   // sag_arka_motor_geri_pwm pini  / output  13

#define fren_lamba 5       // fren_lamba pini  / output
#define sol_sinyal 18      // sol_sinyal pini  / output
#define sag_sinyal 19      // sag_sinyal pini  / output
#define oto_manual_led 23  // oto_manual led pini  / output

//#define duz_double_ackerman     21   // double ackerman - lcd_sda pini
//#define ters_double_ackerman    22   // ters double ackerman lcd_scl pini

#define dac_1 25  //
#define dac_2 26  //

#define WINDOW_SIZE_D 1000   // direksiyon konum potu okuma filtre örnek sayısı
#define WINDOW_SIZE_AD 1000  // direksiyon konum potu okuma filtre örnek sayısı

int INDEX_D = 0;  // direksiyon konum potu okuma filtre değişkenleri
int SUM_D = 0;
int READINGS_D[WINDOW_SIZE_D];
int AVERAGED_D = 0;

int INDEX_AD = 0;  // direksiyon konum potu okuma filtre değişkenleri
int SUM_AD = 0;
int READINGS_AD[WINDOW_SIZE_AD];
int AVERAGED_AD = 0;

int OD_pot_ham = 0;   // ham direksiyon konum pot değeri
int OD_konum_deger = 0;  // filtrelenmiş direksiyon konum pot değeri
int OD_pot_min = 1584;    // ön direksiyon potu min değeri (en sol)
int OD_pot_max = 2406;    // ön direksiyon potu max değeri (en sağ)
int OD_pot_tolerans = 5;  // pot orta değerleri +-tolerans değeri

int AD_pot_ham = 0;  // ham direksiyon konum pot değeri
int AD_konum_deger = 0;  // filtrelenmiş arka direksiyon konum pot değeri
int AD_pot_min = 1549;    // arka direksiyon potu min değeri (en sol)
int AD_pot_max = 2635;    // arka direksiyon potu max değeri (en sağ)
int AD_pot_tolerans = 5;  // pot orta değerleri +-tolerans değeri

int Kumanda_pot_OD = 0;   // ham Kumanda konum pot değeri
int Kumanda_deger_OD = 0;  // filtrelenmiş Kumanda konum pot değeri
int Kumanda_pot_OD_min = 1;    // ön Kumanda potu min değeri
int Kumanda_pot_OD_max = 4095;    // ön Kumanda potu max değeri
int Kumanda_pot_OD_tolerans = 5;  // pot orta değerleri +-tolerans değeri

int Kumanda_pot_HZ = 0;   // hız ham Kumanda konum pot değeri
int Kumanda_deger_HZ = 0;  // hız filtrelenmiş Kumanda konum pot değeri
int Kumanda_pot_HZ_min = 1;    // hız  Kumanda potu min değeri
int Kumanda_pot_HZ_max = 4095;    // hız  Kumanda potu max değeri
int Kumanda_pot_HZ_tolerans = 5;  // pot orta değerleri +-tolerans değeri

int Kumanda_pot_AD = 0;   // arka ham Kumanda konum pot değeri
int Kumanda_deger_AD = 0;  // arka filtrelenmiş Kumanda konum pot değeri
int Kumanda_pot_AD_min = 1;    // arka Kumanda potu min değeri
int Kumanda_pot_AD_max = 4095;    // arka Kumanda potu max değeri
int Kumanda_pot_AD_tolerans = 5;  // pot orta değerleri +-tolerans değeri

int hiz_direksiyon_sag_OD = 0;  // direksiyon sağa dönüş hızı
int hiz_direksiyon_sol_OD = 0;  // direksiyon sola dönüş hızı

int hiz_direksiyon_sag_AD = 0;  // direksiyon sağa dönüş hızı
int hiz_direksiyon_sol_AD = 0;  // direksiyon sola dönüş hızı

int hiz_sol = 0;  // sol arka motor hızı
int hiz_sag = 0;  // sol arka motor hızı

int hiz_sol_ileri = 0;  // sol on motor ileri hızı
int hiz_sol_geri = 0;   // sol on motor geri hızı

int hiz_sag_ileri = 0;  // sağ on motor ileri hızı
int hiz_sag_geri = 0;   // sağ on motor geri hızı

int Sinyal_fren = 1;  // fren_lamba durumu
int Sinyal_sol = 0;   // sol_sinyal durumu
int Sinyal_sag = 0;   // sag_sinyal durumu
int motor_ilerix = 0;
int motor_gerix = 0;
int motor_ileri = 0;
int motor_geri = 0;


int Min_direksiyon_orta_oto_OD = 90;   // Min direksiyon orta değeri otomatik direksiyon ortalama için
int Max_direksiyon_orta_oto_OD = 110;  // Max direksiyon orta değeri otomatik direksiyon ortalama için
// aşağıdaki değerler için üstteki değerler max alınır
int Min_direksiyon_orta_oto_AD = 90;   // Min direksiyon orta değeri otomatik direksiyon ortalama için
int Max_direksiyon_orta_oto_AD = 110;  // Max direksiyon orta değeri otomatik direksiyon ortalama için

// aşağıdaki değerler için üstteki değerler max alınır

//************************************
int komut = 10000;
int komut_ileri_geri_oto = 500;
bool ums_state = false;  //false dur true ilerle
bool otonomMod = false;
int arka_direksiyon_komut, on_direksiyon_komut, hiz_komut = 0;
bool firstCycle = true;

//4095-2600 geri, 2400-0 ileri
//ön arka 0 sol, 4095 sağ

const int min_hiz_kumanda_val = 2800; // kumanda hız potu ortada durduğu konumun toleransı
const int max_hiz_kumanda_val = 2200;

bool last_otonom_manuel_buton_state, otonom_manuel_buton_state;

int ledState;
unsigned long previousMillis = 0;

const float tekerCapi = 34.0;  // cm
const float tekerArasi = 122.0;  // cm
const float arabaUzunlugu = 170.0;  // cm (varsayılan değer, gerçek değeri kullanın)

int direksiyon =0;
float direksiyonAcisi;
float radyanAci;
float donusYaricapi;
float icYaricap;
float disYaricap;
float icTekerHizi, disTekerHizi;
int solMotorHizi, sagMotorHizi;
int hiz = 0;

// nextion na yollanacak değişkenler
int NOD_pot_ham = 0;   // ham direksiyon konum pot değeri
int NOD_konum_deger = 0;  // filtrelenmiş direksiyon konum pot değeri
int NOD_pot_min = OD_pot_min;    // ön direksiyon potu min değeri
int NOD_pot_max = OD_pot_max;    // ön direksiyon potu max değeri
int NOD_pot_tolerans = 5;  // pot orta değerleri +-tolerans değeri

int NAD_pot_ham = 0;  // ham direksiyon konum pot değeri
int NAD_konum_deger = 0;  // filtrelenmiş arka direksiyon konum pot değeri
int NAD_pot_min = AD_pot_min;    // ön direksiyon potu min değeri
int NAD_pot_max = AD_pot_max;    // ön direksiyon potu max değeri
int NAD_pot_tolerans = 5;  // pot orta değerleri +-tolerans değeri

int NKumanda_pot_OD = 0;   // ham Kumanda konum pot değeri
int NKumanda_deger_OD = 0;  // filtrelenmiş Kumanda konum pot değeri
int NKumanda_pot_OD_min = Kumanda_pot_OD_min;    // ön Kumanda potu min değeri
int NKumanda_pot_OD_max = Kumanda_pot_OD_max;    // ön Kumanda potu max değeri
int NKumanda_pot_OD_tolerans = 5;  // pot orta değerleri +-tolerans değeri

int NKumanda_pot_HZ = 0;   // hız ham Kumanda konum pot değeri
int NKumanda_deger_HZ = 0;  // hız filtrelenmiş Kumanda konum pot değeri
int NKumanda_pot_HZ_min = Kumanda_pot_HZ_min;    // hız  Kumanda potu min değeri
int NKumanda_pot_HZ_max = Kumanda_pot_HZ_max;    // hız  Kumanda potu max değeri
int NKumanda_pot_HZ_tolerans = 5;  // hız  Kumanda potu +-tolerans değeri

int NKumanda_pot_AD = 0;   // arka ham Kumanda konum pot değeri
int NKumanda_deger_AD = 0;  // arka filtrelenmiş Kumanda konum pot değeri
int NKumanda_pot_AD_min = Kumanda_pot_AD_min;    // arka Kumanda potu min değeri
int NKumanda_pot_AD_max = Kumanda_pot_AD_max;    // arka Kumanda potu max değeri
int NKumanda_pot_AD_tolerans = 5;  // arka Kumanda potu +-tolerans değeri

int NPwm_sol = 0;  // sol arka motor Pwm
int NPwm_sag = 0;

int NRpm_sol = 0;  // sol arka motor RPM
int NRpm_sag = 0;

int Nhiz_sol = 0;  // sol arka motor hızı
int Nhiz_sag = 0;

String oto_man_durum;
int oto_man_bco;
int Diferansiyel=0;
String EkranVeri ="0,0,0,0,0,0,0";
int engel_izin=2000; // gömülü engel sensör 2001=aktif / 2000=pasif

// ======================= ESP-NOW (servo kartla haberlesme) =======================
// Servo karti (Ethernet/MQTT) PC'den gelen komutlari ESP-NOW ile buraya iletiyor;
// bu kart WiFi router'a baglanmadan da surulebiliyor. Ayni kanaldan geri bildirim de
// servo karta gonderiliyor, o da MQTT topic'lerine dagitiyor.
uint8_t ESP_NOW_YAYIN_ADRESI[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

int esp_now_komut = 500;               // en son surus komutu (KomutOku formatinda)
unsigned long esp_now_son_alinma_ms = 0;
unsigned long son_komut_alinma_ms = 0; // TCP veya ESP-NOW, hangisi son geldiyse
#define ESP_NOW_KOMUT_ZAMAN_ASIMI_MS 500  // bu sureden taze olmayan komutla surulmez (guvenlik)

int manuel_sinyal_override = 0;  // 0 kapali, 1 sol, 2 sag - otomatik hesaba oncelikli

#define FAR_PIN -1  // TODO: bos GPIO bulunamadi, farlar icin gercek pimi buraya yaz
bool far_acik = false;

// manuel modda WiFi.mode(WIFI_OFF) cagrilinca ESP-NOW'un peer/callback kaydi
// siliniyor; otonom moda donulunce WiFi tekrar acilsa bile ESP-NOW yeniden
// kurulmadan calismiyordu. Bu bayrak otonom moda her donuste yeniden kurulmasi
// gerekip gerekmedigini takip eder.
bool esp_now_hazir = false;

void far_ayarla(bool acik) {
  far_acik = acik;
#if FAR_PIN >= 0
  digitalWrite(FAR_PIN, acik ? HIGH : LOW);
#endif
}

void esp_now_veri_geldi(const esp_now_recv_info_t *bilgi, const uint8_t *veri, int uzunluk) {
  (void)bilgi;

  String gelen;
  gelen.reserve(uzunluk);
  for (int i = 0; i < uzunluk; i++) {
    gelen += (char)veri[i];
  }
  gelen.trim();

  if (gelen.substring(0, 2) == "SN") {
    esp_now_komut = gelen.substring(2, 6).toInt();
    esp_now_son_alinma_ms = millis();
    son_komut_alinma_ms = esp_now_son_alinma_ms;
  } else if (gelen == "DF1") {
    Diferansiyel = 1;
  } else if (gelen == "DF0") {
    Diferansiyel = 0;
  } else if (gelen == "SG0") {
    manuel_sinyal_override = 0;
  } else if (gelen == "SG1") {
    manuel_sinyal_override = 1;
  } else if (gelen == "SG2") {
    manuel_sinyal_override = 2;
  } else if (gelen == "FR1") {
    far_ayarla(true);
  } else if (gelen == "FR0") {
    far_ayarla(false);
  }
}

void esp_now_baslat() {
#if FAR_PIN >= 0
  pinMode(FAR_PIN, OUTPUT);
#endif

  WiFi.mode(WIFI_STA);

  // WiFi.mode() dönünce radyo her zaman hemen hazır olmuyor; MAC adresi
  // sıfır (00:00:00:00:00:00) ise ESP-NOW hic calismaz.
  uint8_t mac[6] = {0};
  int denenen = 0;
  do {
    WiFi.macAddress(mac);
    if (mac[0] || mac[1] || mac[2] || mac[3] || mac[4] || mac[5]) {
      break;
    }
    delay(50);
    denenen++;
  } while (denenen < 20);

  if (mac[0] == 0 && mac[1] == 0 && mac[2] == 0 && mac[3] == 0 && mac[4] == 0 && mac[5] == 0) {
    Serial.println("ESP-NOW HATA: 1 sn sonra hala MAC adresi sifir, WiFi radyosu baslamadi!");
  }

  // manuel<->otonom gecislerinde WiFi kapat/ac ESP-NOW durumunu sifirliyor;
  // temiz bir baslangic icin bu fonksiyon her cagrildiginda once eskisi
  // kapatilip yeniden kuruluyor (bkz. esp_now_hazir, otonom() ve manual()).
  esp_now_deinit();

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW baslatilamadi!");
    esp_now_hazir = false;
    return;
  }
  esp_now_register_recv_cb(esp_now_veri_geldi);

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, ESP_NOW_YAYIN_ADRESI, 6);
  peer.channel = 0;
  peer.encrypt = false;
  esp_now_add_peer(&peer);

  esp_now_hazir = true;

  Serial.print("Bu kartin MAC adresi: ");
  Serial.println(WiFi.macAddress());
}

bool esp_now_komut_taze() {
  return (millis() - esp_now_son_alinma_ms) < ESP_NOW_KOMUT_ZAMAN_ASIMI_MS;
}

unsigned long son_geri_bildirim_ms = 0;
#define GERI_BILDIRIM_PERIYODU_MS 200

// FB,<mod>,<hizSol>,<hizSag>,<sonKomutMs>,<dif>,<sinyal>,<far>
void esp_now_geri_bildirim_gonder() {
  if (millis() - son_geri_bildirim_ms < GERI_BILDIRIM_PERIYODU_MS) {
    return;
  }
  son_geri_bildirim_ms = millis();

  char paket[80];
  snprintf(paket, sizeof(paket), "FB,%d,%d,%d,%lu,%d,%d,%d",
           otonomMod ? 1 : 0,
           hiz_sol, hiz_sag,
           son_komut_alinma_ms,
           Diferansiyel,
           Sinyal_sag ? 2 : (Sinyal_sol ? 1 : 0),
           far_acik ? 1 : 0);

  esp_now_send(ESP_NOW_YAYIN_ADRESI, (const uint8_t *)paket, strlen(paket));
}

// Gomulu LED (Led, GPIO2) servo karttaki gibi surekli yanip soner - kod
// hicbir veri gelmese bile calistigini gosterir.
unsigned long son_led_kalp_ms = 0;
bool led_kalp_durumu = false;

void led_kalp_atisi() {
  if (millis() - son_led_kalp_ms < 500) {
    return;
  }
  son_led_kalp_ms = millis();
  led_kalp_durumu = !led_kalp_durumu;
  digitalWrite(Led, led_kalp_durumu);
}
//--------------------------------------------------------------------------------------------------------
void setup()
{
  Serial.begin(115200);
  Serial.setTimeout(1);

  Serial2.begin(512000, SERIAL_8N1, RXD2, TXD2);
  nextion.begin(512000); //   921600  https://nextion.tech/instruction-set/
  Serial2.setTimeout(1);

  pinMode(ileri_geri_role, OUTPUT);
  pinMode(direksiyon_on_sol_pwm, OUTPUT);
  pinMode(direksiyon_on_sag_pwm, OUTPUT);
  pinMode(direksiyon_arka_sag_pwm, OUTPUT);
  pinMode(direksiyon_arka_sol_pwm, OUTPUT);
  pinMode(fren_lamba, OUTPUT);
  pinMode(sol_sinyal, OUTPUT);
  pinMode(sag_sinyal, OUTPUT);
  pinMode(oto_manual_led, OUTPUT);

  pinMode(reset_led_pin, OUTPUT);
  pinMode(ums_start, INPUT);
  pinMode(ums_stop, INPUT);
  pinMode(on_direksiyon_kumanda_pin, INPUT);
  pinMode(arka_direksiyon_kumanda_pin, INPUT);
  pinMode(hiz_kumanda_pin, INPUT);
  pinMode(on_direksiyon_kumanda_pin, INPUT);
  pinMode(arka_direksiyon_kumanda_pin, INPUT);
  pinMode(hiz_kumanda_pin, INPUT);
  pinMode(otonom_manuel_buton_pin, INPUT_PULLDOWN);
  pinMode ( Led,       OUTPUT);

  pinMode(RXD1, INPUT);


  hiz_sag_ileri = 0;
  hiz_sol_ileri = 0;

  dacWrite(DAC1, hiz_sag_ileri);
  dacWrite(DAC2, hiz_sol_ileri);
  digitalWrite(reset_led_pin, LOW);
//----------
  Serial2.print("rest"); // Nextion ekranını resetle
  Serial2.write(0xFF);
  Serial2.write(0xFF);
  Serial2.write(0xFF);
//----------
  esp_now_baslat();
//----------

}
//--------------------------------------------------------------------------------------------------------
void loop()
{

otonom_manuel_gecis();


  while (ums_state)
  {
    digitalWrite(oto_manual_led, otonomMod);

    if (!otonomMod) {WiFi.mode(WIFI_OFF); esp_now_hazir = false; digitalWrite(Led, LOW); manual();} // manual mod. el kumandasından veri al   el_kumandasi();

    if (otonomMod)  {otonom();}
  }


Serial.println("car off, blink");
blink_oto_manual_led();
car_off();  // tekrar connect olduğunda son halden devam ediyor, etmemesi için değişkenler sıfırlanabilir
ekran_oku();
esp_now_geri_bildirim_gonder();
led_kalp_atisi();

}
//--------------------------------------------------------------------------------------------------------
void nextionYaz()
{
nextion.writeNum("n0.val",  NOD_konum_deger);
nextion.writeNum("n1.val",  NAD_konum_deger);
nextion.writeNum("n2.val",  NKumanda_deger_OD);
nextion.writeNum("n3.val",  NKumanda_deger_HZ);
nextion.writeNum("n4.val",  NKumanda_deger_AD);

nextion.writeNum("n5.val",  NOD_pot_ham);
nextion.writeNum("n6.val",  NAD_pot_ham);
nextion.writeNum("n7.val",  NKumanda_pot_OD);
nextion.writeNum("n8.val",  NKumanda_pot_HZ);
nextion.writeNum("n9.val",  NKumanda_pot_AD);

nextion.writeNum("n10.val", NOD_pot_min);
nextion.writeNum("n11.val", NAD_pot_min);
nextion.writeNum("n12.val", NKumanda_pot_OD_min);
nextion.writeNum("n13.val", NKumanda_pot_HZ_min);
nextion.writeNum("n14.val", NKumanda_pot_AD_min);

nextion.writeNum("n15.val", NOD_pot_max);
nextion.writeNum("n16.val", NAD_pot_max);
nextion.writeNum("n17.val", NKumanda_pot_OD_max);
nextion.writeNum("n18.val", NKumanda_pot_HZ_max);
nextion.writeNum("n19.val", NKumanda_pot_AD_max);

nextion.writeNum("n29.val", NPwm_sol);
nextion.writeNum("n31.val", NPwm_sag);

nextion.writeStr("t18.txt", oto_man_durum);
nextion.writeNum("t18.bco", oto_man_bco);
//nextion.writeNum("t16.bco", oto_man_bco);
nextion.writeNum("t23.bco", oto_man_bco);
//nextion.writeNum("t38.bco", oto_man_bco);
}
//--------------------------------------------------------------------------------------------------------
void diferansiyel_hesapla()
{
//  hiz bilgisi calculate_oto() daki  //***********  ile işaretli satırlardan alınıyor

  direksiyon = OD_konum_deger;

  direksiyonAcisi = map(direksiyon, 0, 200, -40, 40);// Direksiyon açısını hesapla (-40 ile 40 derece arası)

  radyanAci = direksiyonAcisi * M_PI / 180.0;
  donusYaricapi = arabaUzunlugu / tan(radyanAci);// Ackerman prensibine göre dönüş yarıçapını hesapla
  icYaricap = donusYaricapi - (tekerArasi / 2);// İç ve dış tekerlek dönüş yarıçaplarını hesapla
  disYaricap = donusYaricapi + (tekerArasi / 2);

  if (direksiyonAcisi != 0) // Tekerlek hızlarını hesapla
  {
    icTekerHizi = (icYaricap / donusYaricapi) * hiz;
    disTekerHizi = (disYaricap / donusYaricapi) * hiz;
  }
  else
  {
    icTekerHizi = disTekerHizi = hiz;
  }

    hiz_sag = disTekerHizi; // Motor hızlarını ayarla
    hiz_sol = icTekerHizi;

    NPwm_sol=hiz_sag;
    NPwm_sag=hiz_sol;
}
//-----------------------------------------------------------------
void manual()
{
  nextion.writeStr("t29.txt", "----------");nextion.writeStr("t34.txt", "----------");nextion.writeStr("t35.txt", "----------");// sonradan düzelt
while (!otonomMod)
{
otonom_manuel_gecis();

ilk_start_kontrol();

  on_direksiyon_komut = map(analogRead(on_direksiyon_kumanda_pin), 0, 4095, 0, 200);
  arka_direksiyon_komut = map(analogRead(arka_direksiyon_kumanda_pin), 0, 4095, 201, 401);

  int rawHiz = analogRead(hiz_kumanda_pin);
  if (rawHiz >= min_hiz_kumanda_val) {
    hiz_komut = map(rawHiz, min_hiz_kumanda_val, 4095, 850, 950);
  } else if (rawHiz <= max_hiz_kumanda_val) {
    hiz_komut = map(rawHiz, max_hiz_kumanda_val, 0, 550, 700);
  } else {
    hiz_komut = 500;
  }

    if (on_direksiyon_komut >= 0 && on_direksiyon_komut <= 200) {
      Min_direksiyon_orta_oto_OD = on_direksiyon_komut - OD_pot_tolerans;  // açılışta direksiyon ortada olmalı
      Max_direksiyon_orta_oto_OD = on_direksiyon_komut + OD_pot_tolerans;  // açılışta direksiyon ortada olmalı
    }

    if (arka_direksiyon_komut >= 201 && arka_direksiyon_komut <= 401)  // ARKA DİREKSİYON
    {
      Min_direksiyon_orta_oto_AD = (arka_direksiyon_komut - 201) - AD_pot_tolerans;  // açılışta direksiyon ortada olmalı
      Max_direksiyon_orta_oto_AD = (arka_direksiyon_komut - 201) + AD_pot_tolerans;  // açılışta direksiyon ortada olmalı
    }

    if (hiz_komut >= 500 && hiz_komut <= 950) {komut_ileri_geri_oto = hiz_komut - 500;}

NKumanda_pot_OD=analogRead(on_direksiyon_kumanda_pin);
NKumanda_pot_HZ=analogRead(hiz_kumanda_pin);
NKumanda_pot_AD=analogRead(arka_direksiyon_kumanda_pin);
NKumanda_deger_OD = on_direksiyon_komut;
NKumanda_deger_HZ = hiz_komut;
NKumanda_deger_AD = arka_direksiyon_komut;
oto_man_durum="MANUAL";
oto_man_bco=63488;

        Direksiyon_oku();
        Direksiyon_ortala_oto_OD();
        Direksiyon_ortala_oto_AD();
        calculate_oto();
        if (Diferansiyel==1) {diferansiyel_hesapla();} //diferansiyel_hesapla();
        if (manuel_sinyal_override==1) {Sinyal_sol=1; Sinyal_sag=0;} else if (manuel_sinyal_override==2) {Sinyal_sol=0; Sinyal_sag=1;}
        nextionYaz();
        action_oto();
        esp_now_geri_bildirim_gonder();
        led_kalp_atisi();
        Serial.println("el_kumandasi");
  }
car_off(); firstCycle = true;
}
//----------------------------------------------------------------------------------------------------------------
void otonom()
{
Serial.println("x1");otonom_manuel_gecis();

if (!esp_now_hazir) {
  esp_now_baslat(); // WiFi'yi acar VE ESP-NOW peer/callback kaydini yeniden kurar
} else {
  WiFi.mode(WIFI_STA); // zaten hazirsa sadece radyo acik kalsin
}

oto_man_durum="OTONOM";
oto_man_bco=1024;
nextion.writeStr("t18.txt", oto_man_durum);
nextion.writeNum("t18.bco", oto_man_bco);
nextion.writeNum("t16.bco", oto_man_bco);
nextion.writeNum("t23.bco", oto_man_bco);
nextion.writeNum("t38.bco", oto_man_bco);

  if (esp_now_komut_taze())
  {
    Serial.println("ESP-NOW ile suruluyor");
    nextion.writeStr("t34.txt", "ESP-NOW");

    while (esp_now_komut_taze())
    {
      otonom_manuel_gecis(); if (!otonomMod) {break;}

      komut = esp_now_komut;
      Serial.print("Komut:");Serial.print(komut);Serial.println(":");nextion.writeStr("t23.txt", String(komut));

      KomutOku();
      if (digitalRead(RXD1)==1 and engel_izin==2001){komut=500;}  // radar ve us den engel sinyali geldiyse dur komutu yolla.
      Direksiyon_oku();
      Direksiyon_ortala_oto_OD();
      Direksiyon_ortala_oto_AD();
      calculate_oto();
      if (Diferansiyel==1) {diferansiyel_hesapla();}
      if (manuel_sinyal_override==1) {Sinyal_sol=1; Sinyal_sag=0;} else if (manuel_sinyal_override==2) {Sinyal_sol=0; Sinyal_sag=1;}
      nextionYaz();
      action_oto();
      esp_now_geri_bildirim_gonder();
      led_kalp_atisi();
    }

    // Komut zaman asimina ugradi (baglanti koptu) -> guvenlik icin dur.
    Serial.println("ESP-NOW komut zaman asimi, duruluyor");
    nextion.writeStr("t34.txt", "----------");
  }
car_off(); firstCycle = true;
}
//-----------------------------------------------------------------------------------------------------------------
void Direksiyon_ortala_oto_OD()  // otonom modda direksiyon kontrol et
{
  if (OD_konum_deger >= Min_direksiyon_orta_oto_OD && OD_konum_deger <= Max_direksiyon_orta_oto_OD) {
    hiz_direksiyon_sag_OD = 0;
    hiz_direksiyon_sol_OD = 0;

    Sinyal_sol = 0;  // sol_sinyal durumu
    Sinyal_sag = 0;  // sag_sinyal durumu
  }

  if (OD_konum_deger < Min_direksiyon_orta_oto_OD) {
    hiz_direksiyon_sag_OD = 0;
    hiz_direksiyon_sol_OD = 255;  //map(Direksiyon_konum,Min_direksiyon_orta_oto,0,Min_hiz_direksiyon_sag,Max_hiz_direksiyon_sag);

    Sinyal_sol = 0;  // sol_sinyal durumu
    Sinyal_sag = 1;  // sag_sinyal durumu
  }

  if (OD_konum_deger > Max_direksiyon_orta_oto_OD) {
    hiz_direksiyon_sag_OD = 255;  //map(Direksiyon_konum,Max_direksiyon_orta_oto,255,Min_hiz_direksiyon_sol,Max_hiz_direksiyon_sol);
    hiz_direksiyon_sol_OD = 0;

    Sinyal_sol = 1;  // sol_sinyal durumu
    Sinyal_sag = 0;  // sag_sinyal durumu
  }
}
//-----------------------------------------------------------------------------------------------------------------
void Direksiyon_ortala_oto_AD()  // otonom modda direksiyon kontrol et
{

  if (AD_konum_deger >= Min_direksiyon_orta_oto_AD && AD_konum_deger <= Max_direksiyon_orta_oto_AD) {
    hiz_direksiyon_sag_AD = 0;
    hiz_direksiyon_sol_AD = 0;

    Sinyal_sol = 0;  // sol_sinyal durumu
    Sinyal_sag = 0;  // sag_sinyal durumu
  }

  if (AD_konum_deger < Min_direksiyon_orta_oto_AD) {
    hiz_direksiyon_sag_AD = 0;
    hiz_direksiyon_sol_AD = 255;  //map(Direksiyon_konum,Min_direksiyon_orta_oto,0,Min_hiz_direksiyon_sag,Max_hiz_direksiyon_sag);

    Sinyal_sol = 0;  // sol_sinyal durumu
    Sinyal_sag = 1;  // sag_sinyal durumu
  }

  if (AD_konum_deger > Max_direksiyon_orta_oto_AD) {
    hiz_direksiyon_sag_AD = 255;  //map(Direksiyon_konum,Max_direksiyon_orta_oto,255,Min_hiz_direksiyon_sol,Max_hiz_direksiyon_sol);
    hiz_direksiyon_sol_AD = 0;

    Sinyal_sol = 1;  // sol_sinyal durumu
    Sinyal_sag = 0;  // sag_sinyal durumu
  }
}
//--------------------------------------------------------------------------------------------------
void action_oto()    //  motorlara ve rölelere enerji ver
{
 analogWrite (direksiyon_on_sag_pwm, hiz_direksiyon_sag_OD);
 analogWrite (direksiyon_on_sol_pwm, hiz_direksiyon_sol_OD);

 analogWrite (direksiyon_arka_sag_pwm, hiz_direksiyon_sag_AD);
 analogWrite (direksiyon_arka_sol_pwm, hiz_direksiyon_sol_AD);

 digitalWrite(sol_sinyal, Sinyal_sol);
 digitalWrite(sag_sinyal, Sinyal_sag);

 dacWrite(DAC1, hiz_sag);
 dacWrite(DAC2, hiz_sol);

}
//--------------------------------------------------------------------------------------------------------
void Direksiyon_oku()  // direksiyon konumunu oku
{
  for (int i = 0; i <= WINDOW_SIZE_D; i++) {
    OD_pot_ham = analogRead(direksiyon_konum_pot_on);

    SUM_D = SUM_D - READINGS_D[INDEX_D];
    READINGS_D[INDEX_D] = OD_pot_ham;
    SUM_D = SUM_D + OD_pot_ham;
    INDEX_D = (INDEX_D + 1) % WINDOW_SIZE_D;

    AVERAGED_D = SUM_D / WINDOW_SIZE_D;
  }

  for (int i = 0; i <= WINDOW_SIZE_AD; i++) {
    AD_pot_ham = analogRead(direksiyon_konum_pot_arka);

    SUM_AD = SUM_AD - READINGS_AD[INDEX_AD];
    READINGS_AD[INDEX_AD] = AD_pot_ham;
    SUM_AD = SUM_AD + AD_pot_ham;
    INDEX_AD = (INDEX_AD + 1) % WINDOW_SIZE_AD;

    AVERAGED_AD = SUM_AD / WINDOW_SIZE_AD;
  }

  OD_konum_deger = map(AVERAGED_D, OD_pot_min, OD_pot_max, 0, 200);  // filtrelenmiş Joistik_X_direksiyon değeri
  AD_konum_deger = map(AVERAGED_AD, AD_pot_min, AD_pot_max, 0, 200);

NOD_pot_ham=AVERAGED_D;
NAD_pot_ham=AVERAGED_AD;
NOD_konum_deger=OD_konum_deger;
NAD_konum_deger=AD_konum_deger;
}
//--------------------------------------------------------------------------------------------------
void Degerleri_serial_yaz()
{
Serial.print("   dk_OD: ");Serial.print(AVERAGED_D);Serial.print(" "); Serial.print(OD_konum_deger);
Serial.print("   dk_AD: ");Serial.print(AVERAGED_AD);Serial.print(" ");Serial.print(AD_konum_deger);

Serial.println("     ");
}
//-----------------------------------------------------------------------------------------------------------------
void calculate_oto()  // otonom modda motor ve röle değerlerini hesapla
{
  //Serial.print("Ham oto komut :");Serial.println(komut_ileri_geri_oto); delay(500);
  //---------Arka Motorlar----------------------------------
  if (komut_ileri_geri_oto == 0)
  {
    //Serial.print("Dur motor_ileri:"); Serial.print(motor_ilerix); Serial.print("  motor_geri:"); Serial.print(motor_gerix); Serial.println("     ");

    motor_ilerix = 0;
    motor_gerix = 0;

    hiz=komut_ileri_geri_oto; //***********

    hiz_sol = 0;
    hiz_sag = 0;
    digitalWrite(fren_lamba, LOW);
//    digitalWrite(oto_manual_led, LOW);
    Sinyal_fren = 1;  // fren_lamba durumu

    komut_ileri_geri_oto = 9999;
  }
  //---------ileri hareket----------------
  if (komut_ileri_geri_oto >= 1 && komut_ileri_geri_oto <= 255)
  {
    //Serial.print("İleri motor_ileri:"); Serial.print(motor_ilerix); Serial.print("  motor_geri:"); Serial.print(motor_gerix); Serial.println("     ");
    if (motor_gerix == 1) {
      dacWrite(DAC1, 0);
      dacWrite(DAC2, 0);
      delay(2000);
    }
    //Serial.print(motor_gerix); Serial.println("     ");
    motor_ilerix = 1;
    motor_gerix = 0;

    hiz=komut_ileri_geri_oto; //***********

    hiz_sol = komut_ileri_geri_oto;
    hiz_sag = komut_ileri_geri_oto;
    digitalWrite(fren_lamba, HIGH);
    digitalWrite(ileri_geri_role, LOW);
    Sinyal_fren = 0;  // fren_lamba durumu

    komut_ileri_geri_oto = 9999;
  }
  //---------geri hareket---------------------
  if (komut_ileri_geri_oto >= 300 && komut_ileri_geri_oto <= 450)
  {
    //Serial.print("Geri motor_ileri:"); Serial.print(motor_ilerix); Serial.print("  motor_geri:"); Serial.print(motor_gerix); Serial.println("     ");
    if (motor_ilerix == 1) {
      dacWrite(DAC1, 0);
      dacWrite(DAC2, 0);
      delay(2000);
    }
    //Serial.print(motor_gerix); Serial.println("     ");
    motor_ilerix = 0;
    motor_gerix = 1;

    int komut_geri = komut_ileri_geri_oto - 300;

    hiz=komut_geri; //***********

    hiz_sol = komut_geri;
    hiz_sag = komut_geri;
    digitalWrite(fren_lamba, LOW);
    digitalWrite(ileri_geri_role, HIGH);
    Sinyal_fren = 0;  // fren_lamba durumu

    komut_ileri_geri_oto = 9999;
  }

NPwm_sol=hiz_sol;
NPwm_sag=hiz_sag;
}
//-------------------------------------------------------------------------------------------------------
void KomutOku()      // otonom mod için
{
    if (komut>=0 && komut<=200)
  {
    Min_direksiyon_orta_oto_OD= komut-OD_pot_tolerans;  // açılışta direksiyon ortada olmalı
    Max_direksiyon_orta_oto_OD= komut+OD_pot_tolerans;  // açılışta direksiyon ortada olmalı
  }

//*******
    if (komut>=201 && komut<=401) // ARKA DİREKSİYON
  {
    Min_direksiyon_orta_oto_AD= (komut-201)-AD_pot_tolerans;  // açılışta direksiyon ortada olmalı
    Max_direksiyon_orta_oto_AD= (komut-201)+AD_pot_tolerans;  // açılışta direksiyon ortada olmalı
  }
//*******
    if (komut>=500 && komut<=950)
  {
   komut_ileri_geri_oto=komut-500;
  }
//********************************************
    if (komut>=1000 && komut<=1200) // yengeç  -  ters double ackerman
  {
    Min_direksiyon_orta_oto_OD= (komut-1000)-OD_pot_tolerans;  // açılışta direksiyon ortada olmalı
    Max_direksiyon_orta_oto_OD= (komut-1000)+OD_pot_tolerans;  // açılışta direksiyon ortada olmalı

    Min_direksiyon_orta_oto_AD= (komut-1000)-AD_pot_tolerans;  // açılışta direksiyon ortada olmalı
    Max_direksiyon_orta_oto_AD= (komut-1000)+AD_pot_tolerans;  // açılışta direksiyon ortada olmalı
  }
//*******
    if (komut>=1201 && komut<=1401) //  double ackerman
  {
    Min_direksiyon_orta_oto_OD= (komut-1201)-OD_pot_tolerans;  // açılışta direksiyon ortada olmalı
    Max_direksiyon_orta_oto_OD= (komut-1201)+OD_pot_tolerans;  // açılışta direksiyon ortada olmalı

    Min_direksiyon_orta_oto_AD= (200-(komut-1201))-AD_pot_tolerans;  // açılışta direksiyon ortada olmalı
    Max_direksiyon_orta_oto_AD= (200-(komut-1201))+AD_pot_tolerans;  // açılışta direksiyon ortada olmalı

  }
//*******
}
//--------------------------------------------------------------------------------------------------
void car_off()    //  motorlara ve rölelere enerji ver
{

// digitalWrite(oto_manual_led, LOW); //turn off

 analogWrite (direksiyon_on_sag_pwm, 0);
 analogWrite (direksiyon_on_sol_pwm, 0);

 analogWrite (direksiyon_arka_sag_pwm, 0);
 analogWrite (direksiyon_arka_sol_pwm, 0);

 digitalWrite(sol_sinyal, LOW);
 digitalWrite(sag_sinyal, LOW);
 digitalWrite(fren_lamba, LOW);

 dacWrite(DAC1, 0);
 dacWrite(DAC2, 0);

OD_pot_ham = 0;             // ham direksiyon konum pot değeri
AD_pot_ham = 0;            // ham direksiyon konum pot değeri

OD_konum_deger=0;           // filtrelenmiş direksiyon konum pot değeri
AD_konum_deger=0;        // filtrelenmiş arka direksiyon konum pot değeri

hiz_direksiyon_sag_OD=0;         // direksiyon sağa dönüş hızı
hiz_direksiyon_sol_OD=0;         // direksiyon sola dönüş hızı

hiz_direksiyon_sag_AD=0;         // direksiyon sağa dönüş hızı
hiz_direksiyon_sol_AD=0;         // direksiyon sola dönüş hızı

hiz_sol=0;                    // sol arka motor hızı
hiz_sag=0;                    // sol arka motor hızı

hiz_sol_ileri=0;              // sol on motor ileri hızı
hiz_sol_geri=0;               // sol on motor geri hızı

hiz_sag_ileri=0;              // sağ on motor ileri hızı
hiz_sag_geri=0;               // sağ on motor geri hızı

Sinyal_fren=1;                // fren_lamba durumu
Sinyal_sol=0;                 // sol_sinyal durumu
Sinyal_sag=0;                 // sag_sinyal durumu

Min_direksiyon_orta_oto_OD=90;   // Min direksiyon orta değeri otomatik direksiyon ortalama için
Max_direksiyon_orta_oto_OD=110;  // Max direksiyon orta değeri otomatik direksiyon ortalama için
                                  // aşağıdaki değerler için üstteki değerler max alınır
Min_direksiyon_orta_oto_AD=90;   // Min direksiyon orta değeri otomatik direksiyon ortalama için
Max_direksiyon_orta_oto_AD=110;  // Max direksiyon orta değeri otomatik direksiyon ortalama için
                                  // aşağıdaki değerler için üstteki değerler max alınır
komut=10000;
komut_ileri_geri_oto=500;

motor_ileri=0;
motor_geri=0;
}
//-----------------------------------------------------------------------------------------------
void ilk_start_kontrol() // el kumandası start konumunda değilse güvenlik için programı kilitler. kumandayı düzelt ve resetle
{
  if (firstCycle and (analogRead(hiz_kumanda_pin) >= min_hiz_kumanda_val or analogRead(hiz_kumanda_pin) <= max_hiz_kumanda_val)) {
      Serial.println("Hızı sıfırla ve kartı resetle!");
      nextion.writeStr("t23.txt", "Tehlike!");nextion.writeNum("t18.bco", 0);nextion.writeNum("t18.pco", 63488);
      nextion.writeStr("t18.txt", "HIZ POTUNU SIFIRLA VE KARTI RESETLE!");nextion.writeNum("t23.bco", 0);nextion.writeNum("t23.pco", 63488);
      digitalWrite(reset_led_pin, HIGH);
    while (1)
    {
      nextion.writeNum("t18.bco", 0);
      nextion.writeNum("t23.bco", 0);
      delay (500);
      nextion.writeNum("t18.bco", 65535);
      nextion.writeNum("t23.bco", 65535);
      delay (500);
    }
  } else {
    firstCycle = false;
  }
}
//--------------------------------------------------------------------------------------------------------
void otonom_manuel_gecis() {
  otonom_manuel_buton_state = digitalRead(otonom_manuel_buton_pin);
  if (last_otonom_manuel_buton_state == HIGH && otonom_manuel_buton_state == LOW) {
    otonomMod = !otonomMod;
    ums_state = true;
  }
  last_otonom_manuel_buton_state = otonom_manuel_buton_state;
}
//--------------------------------------------------------------------------------------------------------
void UMS() {

//  if (digitalRead(otonom_manuel_buton_pin)) {
//    ums_state = true;
//  }

  if (digitalRead(ums_start)) {
    ums_state = true;
    otonomMod = true;
  }
  if (digitalRead(ums_stop)) {
    ums_state = false;
    otonomMod = false;
  }
}
//--------------------------------------------------------------------------------------------------------
void blink_oto_manual_led() {
  unsigned long currentMillis = millis();
  if (currentMillis - previousMillis >= 1000) {
    // save the last time you blinked the LED
    previousMillis = currentMillis;

    // if the LED is off turn it on and vice-versa:
    ledState = !ledState;

    // set the LED with the ledState of the variable:
    digitalWrite(oto_manual_led, ledState);
  }
}
//-----------------------------------------------------------------------------------------------------------------
//-------------------------------------------------------------------------------
void ekran_oku()
{
if (Serial2.available() > 0)
  {
    EkranVeri = Serial2.readString();

    if (EkranVeri=="DF0"){Diferansiyel=0; nextion.writeStr("EDF.txt", "OFF");} if (EkranVeri=="DF1"){Diferansiyel=1; nextion.writeStr("EDF.txt", "ON");}
//    if (LimitVeri.substring(0, 3)=="VL+"){voltLimit++ ;} if (LimitVeri.substring(0, 3)=="VL-"){voltLimit-- ;}
//    if (LimitVeri.substring(0, 3)=="CL+"){capLimit++  ;} if (LimitVeri.substring(0, 3)=="CL-"){capLimit--  ;}
//    if (LimitVeri.substring(0, 3)=="AL+"){akimLimit++ ;} if (LimitVeri.substring(0, 3)=="AL-"){akimLimit-- ;}
//    if (LimitVeri.substring(0, 3)=="HL+"){hizLimit++  ;} if (LimitVeri.substring(0, 3)=="HL-"){hizLimit--  ;}
//    if (LimitVeri.substring(0, 3)=="IL+"){isiLimit++  ;} if (LimitVeri.substring(0, 3)=="IL-"){isiLimit--  ;}
//    if (LimitVeri.substring(0, 3)=="GL+"){gazLimit++  ;} if (LimitVeri.substring(0, 3)=="GL-"){gazLimit--  ;}
//    if (LimitVeri.substring(0, 3)=="ZL+"){izLimit++   ;} if (LimitVeri.substring(0, 3)=="ZL-"){izLimit--   ;}
   // Serial2.clear();
  }
}
