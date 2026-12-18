// =====================================================================
//  main.cpp a 2 taches - a copier-coller en entier dans src/main.cpp
//
//  Avant : 6 taches (CAN_RX, passerelle, CAN_TX, servo, moteur, securite)
//  Maintenant : 2 taches
//
//   - tache_principale (priorite 3, toutes les 1 ms)
//       reception CAN, reponse a 0x44, envoi CAN, moteur pas a pas,
//       securite (toutes les 10 ms)
//       -> elle ne parle JAMAIS au servo, donc elle ne peut pas etre bloquee
//          par lui : la reponse 0x100 part a chaque 0x44.
//
//   - tache_servo (priorite 1, toutes les 20 ms)
//       SEULE tache qui parle au servo : lecture position, ordres 0x15,
//       statut, coupure / reactivation demandees par la securite.
//       -> plus besoin de Mutex_servo.
//
//  Aucune modification de la bibliotheque ni de platformio.ini.
// =====================================================================
#include <Arduino.h>
#include <STM32FreeRTOS.h>
#include "STM32_CAN.h"
#include <HerkulexServo.h>
#include <AccelStepper.h>

const int PIN_STEP = PA4;
const int PIN_DIR = PA3;
const int PIN_EN = PB1;
const int PIN_STBY = PA5;
const int PIN_M0 = PB0;
const int PIN_N1 = PA7;
const int PIN_N2 = PA6;

HerkulexServoBus herkulex_bus(Serial1);
HerkulexServo my_servo(herkulex_bus, 0xFD);

STM32_CAN Can1(CAN1, DEF); // PA 11 et 12

QueueHandle_t q_tx_msg;    // trames d'erreur servo a envoyer (tache_servo -> tache_principale)
QueueHandle_t q_angle_msg; // ordres d'angle 0x15 (tache_principale -> tache_servo)

SemaphoreHandle_t Mutex;   // protege Serial (les 2 taches affichent)
AccelStepper stepper(AccelStepper::DRIVER, PIN_STEP, PIN_DIR);

// Variables watchdog / sécurité
volatile TickType_t last_time = 0;     // derniere trame CAN recue
volatile TickType_t last_receive = 0;  // derniere position renvoyee
volatile bool panne_servo = false;
volatile bool systeme_actif = true;

// Demandes de la securite vers la tache servo
volatile bool ordre_couper_servo = false;
volatile bool ordre_reactiver_servo = false;

// Derniere position lue sur le servo (degres), ecrite par tache_servo
volatile int16_t derniere_position = 0;

// Attente max d'une reponse du servo. La bibliotheque attend jusqu'a
// 100 ms x 6 essais et renvoie l'ancienne reponse en cas d'echec ;
// nos fonctions de lecture attendent 10 ms max et disent si ca a marche.
#define HERKULEX_TIMEOUT_MS 10

void tache_principale(void *pvParameters);
void tache_servo(void *pvParameters);

void repondre_position(void);
void afficher_erreur(uint8_t erreur);
void securite(TickType_t now);
void envoie_ordre(int position_deg, float vitesse);
bool herkulex_requete(HerkulexCommand cmd, const uint8_t *data, uint8_t len, uint8_t *rep, uint8_t rep_len);
bool lire_position_servo(int16_t &deg);
bool lire_statut_servo(uint8_t &erreur);

void setup()
{
    Serial.begin(115200);
    Serial1.setRx(PB_7);
    Serial1.setTx(PB_6);
    Serial1.begin(115200);

    Mutex = xSemaphoreCreateMutex();

    Can1.begin();
    Can1.setBaudRate(1000000);

    q_tx_msg = xQueueCreate(3, sizeof(CAN_message_t));
    q_angle_msg = xQueueCreate(2, sizeof(CAN_message_t));

    pinMode(PIN_STBY, OUTPUT);
    pinMode(PIN_EN, OUTPUT);
    pinMode(PIN_M0, OUTPUT);
    pinMode(PIN_N1, OUTPUT);
    pinMode(PIN_N2, OUTPUT);

    digitalWrite(PIN_STBY, HIGH);
    digitalWrite(PIN_EN, HIGH);
    digitalWrite(PIN_M0, LOW);
    digitalWrite(PIN_N1, LOW);
    digitalWrite(PIN_N2, LOW);

    stepper.enableOutputs();

    xTaskCreate(tache_principale, "principale", 200, NULL, 3, NULL);
    xTaskCreate(tache_servo, "servo", 180, NULL, 1, NULL);

    last_time = xTaskGetTickCount();
    last_receive = last_time;
    vTaskStartScheduler();

    Serial.println("Insufficient RAM");
    while (1)
        ;
}

void loop()
{
}

// ---------------------------------------------------------------------
//  TACHE PRINCIPALE : CAN + moteur pas a pas + securite (periode 1 ms)
// ---------------------------------------------------------------------
void tache_principale(void *pvParameters)
{
    CAN_message_t rx;
    CAN_message_t tx;
    int16_t pas;
    uint16_t vitesse;
    uint8_t compteur_secu = 0;

    stepper.setAcceleration(100);
    TickType_t xLastWakeTime = xTaskGetTickCount();

    while (1)
    {
        // 1) Reception : on traite toutes les trames en attente
        while (Can1.read(rx))
        {
            last_time = xTaskGetTickCount();

            if (rx.id == 0x44)
            {
                repondre_position();
            }
            else if (rx.id == 0x10) // distance du pas a pas
            {
                if (systeme_actif) // systeme coupe : ordre ignore
                {
                    pas = (int16_t)(rx.buf[0] | (rx.buf[1] << 8));
                    vitesse = (uint16_t)(rx.buf[2] | (rx.buf[3] << 8));
                    stepper.setMaxSpeed(vitesse);
                    stepper.move(pas);
                }
            }
            else if (rx.id == 0x15) // angle consigne servo
            {
                xQueueSend(q_angle_msg, &rx, 0);
            }
        }

        // 2) Envoi des trames d'erreur preparees par la tache servo
        while (xQueueReceive(q_tx_msg, &tx, 0) == pdTRUE)
        {
            Can1.write(tx);
            afficher_erreur(tx.buf[0]);
        }

        // 3) Moteur pas a pas
        if (systeme_actif)
            stepper.run();
        else
            stepper.stop();

        // 4) Securite toutes les 10 ms
        if (++compteur_secu >= 10)
        {
            compteur_secu = 0;
            securite(xTaskGetTickCount());
        }

        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1));
    }
}

// Reponse a 0x44 : derniere position connue, sans attendre le servo
void repondre_position(void)
{
    CAN_message_t position;
    int16_t angle = derniere_position;

    position.id = 0x100;
    position.len = 3;
    position.buf[0] = my_servo.getID(); // simple variable, pas d'acces au bus
    position.buf[1] = (uint8_t)(angle);
    position.buf[2] = (uint8_t)(angle >> 8);

    if (Can1.write(position))
    {
        last_receive = xTaskGetTickCount();
    }

    xSemaphoreTake(Mutex, portMAX_DELAY);
    Serial.print("Position servo : ");
    Serial.println(angle);
    xSemaphoreGive(Mutex);
}

void afficher_erreur(uint8_t erreur)
{
    xSemaphoreTake(Mutex, portMAX_DELAY);
    if ((erreur & 0x10) == 0x10)
        Serial.println("Alerte blocage");
    if ((erreur & 0x04) == 0x04)
        Serial.println("Alerte surchauffe");
    if ((erreur & 0x01) == 0x01)
        Serial.println("Alerte tension");
    if ((erreur & 0x02) == 0x02)
        Serial.println("Angle max depasse");
    if ((erreur & 0x08) == 0x08)
        Serial.println("packet invalide");
    if ((erreur & 0x80) == 0x80)
        Serial.println("Servo ne repond pas");
    xSemaphoreGive(Mutex);
}

// Appelee toutes les 10 ms par la tache principale
void securite(TickType_t now)
{
    static TickType_t time_disable = 0;

    bool timeout_can = ((now - last_time) >= pdMS_TO_TICKS(500));
    bool no_reponse_servo = ((now - last_receive) >= pdMS_TO_TICKS(500));

    if ((panne_servo || timeout_can || no_reponse_servo) && systeme_actif)
    {
        systeme_actif = false;
        digitalWrite(PIN_EN, LOW);  // pas a pas coupe tout de suite
        ordre_couper_servo = true;  // la tache servo coupe le couple
        time_disable = now;

        xSemaphoreTake(Mutex, portMAX_DELAY);
        if (panne_servo)
            Serial.println("SECURITE : desactive (panne servo)");
        if (timeout_can)
            Serial.println("SECURITE : desactive (timeout CAN)");
        if (no_reponse_servo)
            Serial.println("SECURITE : desactive (pas de reponse position)");
        xSemaphoreGive(Mutex);
    }
    else if (!systeme_actif && !ordre_reactiver_servo && ((now - time_disable) >= pdMS_TO_TICKS(3000)) && !timeout_can && !no_reponse_servo)
    {
        // la tache servo fait reboot + couple, puis remet systeme_actif a true
        panne_servo = false;
        ordre_reactiver_servo = true;
    }
}

// ---------------------------------------------------------------------
//  TACHE SERVO : seule tache qui parle au servo (periode ~20 ms)
// ---------------------------------------------------------------------
void tache_servo(void *pvParameters)
{
    CAN_message_t ordre_servo;
    CAN_message_t erreur_servo;
    int16_t angle_norm;
    int16_t angle_cons;
    int16_t pos;
    uint8_t code_erreur;
    uint8_t echecs = 0;   // lectures de statut ratees d'affilee
    uint8_t compteur = 0;

    erreur_servo.id = 0x20;
    erreur_servo.len = 1;

    my_servo.setTorqueOn();

    while (1)
    {
        // Demandes de la securite
        if (ordre_couper_servo)
        {
            my_servo.setTorqueOff();
            ordre_couper_servo = false;
        }
        if (ordre_reactiver_servo)
        {
            my_servo.reboot();
            vTaskDelay(pdMS_TO_TICKS(500));
            my_servo.setTorqueOn();
            digitalWrite(PIN_EN, HIGH);
            echecs = 0;
            systeme_actif = true;
            ordre_reactiver_servo = false;

            xSemaphoreTake(Mutex, portMAX_DELAY);
            Serial.println("SECURITE : active");
            xSemaphoreGive(Mutex);
        }

        // Position lue a chaque tour, meme systeme coupe (pour la reponse 0x44)
        if (lire_position_servo(pos))
            derniere_position = pos;

        if (!systeme_actif)
        {
            xQueueReset(q_angle_msg);
            echecs = 0;
        }
        else
        {
            // Ordre d'angle 0x15
            if (xQueueReceive(q_angle_msg, &ordre_servo, 0))
            {
                angle_norm = (uint16_t)(ordre_servo.buf[0] | (ordre_servo.buf[1] << 8));
                angle_cons = angle_norm - 160;
                envoie_ordre(angle_cons, 5);
            }

            // Statut toutes les 100 ms (5 tours de 20 ms)
            if (++compteur >= 5)
            {
                compteur = 0;
                code_erreur = 0x00;

                if (lire_statut_servo(code_erreur))
                {
                    echecs = 0;
                }
                else
                {
                    code_erreur = 0x00;
                    if (++echecs >= 3) // 3 echecs d'affilee = servo muet
                        code_erreur = 0x80;
                }

                if (code_erreur != 0x00)
                {
                    panne_servo = true;
                    erreur_servo.buf[0] = code_erreur;
                    xQueueSend(q_tx_msg, &erreur_servo, 0);
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

void envoie_ordre(int position_deg, float vitesse)
{
    uint16_t position_brute;
    float temps_ms;
    uint16_t play_time;
    int pos_deg_depart = derniere_position; // lue il y a 20 ms max
    int delta_pos;

    if (position_deg > 155)
        position_deg = 155;
    if (position_deg < -155)
        position_deg = -155;

    position_brute = 512 + ((position_deg) / 0.325);
    delta_pos = abs(position_deg - pos_deg_depart);
    temps_ms = (delta_pos / vitesse) * 1000;
    play_time = temps_ms / 11.2;

    if (play_time > 255)
        play_time = 255;
    if (play_time < 1)
        play_time = 1;

    herkulex_bus.prepareIndividualMove();
    my_servo.setPosition(position_brute, (uint8_t)play_time);
    herkulex_bus.executeMove();
}

// Envoie une commande au servo et attend sa reponse HERKULEX_TIMEOUT_MS max.
// Renvoie false si pas de reponse valide. rep recoit les rep_len octets de donnees.
// Utilise sendPacket() de la bibliotheque, mais lit la reponse nous-memes.
bool herkulex_requete(HerkulexCommand cmd, const uint8_t *data, uint8_t len, uint8_t *rep, uint8_t rep_len)
{
    uint8_t buf[20];
    uint8_t n = 0;
    const uint8_t taille = 7 + rep_len;                       // taille du paquet reponse
    const uint8_t id = my_servo.getID();
    const uint8_t cmd_ack = static_cast<uint8_t>(cmd) | 0x40; // le servo repond avec cmd + 0x40

    if (taille > sizeof(buf))
        return false;

    while (Serial1.available()) // on jette ce qui trainait
        Serial1.read();

    herkulex_bus.sendPacket(id, cmd, data, len);

    TickType_t debut = xTaskGetTickCount();
    while ((xTaskGetTickCount() - debut) < pdMS_TO_TICKS(HERKULEX_TIMEOUT_MS))
    {
        while (Serial1.available())
        {
            uint8_t b = Serial1.read();

            if (n < 2 && b != 0xFF) // on attend l'en-tete FF FF
            {
                n = 0;
                continue;
            }
            buf[n++] = b;

            if (n == 3 && buf[2] != taille) // mauvaise taille : on resynchronise
            {
                n = 0;
                continue;
            }

            if (n == taille)
            {
                uint8_t cs1 = buf[2] ^ buf[3] ^ buf[4];
                for (uint8_t i = 7; i < taille; i++)
                    cs1 ^= buf[i];
                cs1 &= 0xFE;
                uint8_t cs2 = (~cs1) & 0xFE;

                if (buf[3] == id && buf[4] == cmd_ack && buf[5] == cs1 && buf[6] == cs2)
                {
                    for (uint8_t i = 0; i < rep_len; i++)
                        rep[i] = buf[7 + i];
                    return true;
                }
                n = 0; // paquet invalide, on cherche le suivant
            }
        }
        vTaskDelay(1); // laisse tourner la tache principale pendant l'attente
    }
    return false;
}

// Position calibree en degres. false si le servo n'a pas repondu.
bool lire_position_servo(int16_t &deg)
{
    // reponse RAM_READ : adresse, longueur, octet bas, octet haut, statut erreur, statut detail
    const uint8_t requete[2] = {static_cast<uint8_t>(HerkulexRamRegister::CalibratedPosition), 2};
    uint8_t rep[6];

    if (!herkulex_requete(HerkulexCommand::RamRead, requete, 2, rep, 6))
        return false;

    uint16_t brut = ((uint16_t)(rep[3] << 8) | rep[2]) & 0x03FF;
    deg = (int16_t)(((int)brut - 512) * 0.325f);
    return true;
}

// Octet d'erreur du servo. false si le servo n'a pas repondu.
bool lire_statut_servo(uint8_t &erreur)
{
    // reponse STAT : statut erreur, statut detail
    uint8_t rep[2];

    if (!herkulex_requete(HerkulexCommand::Stat, nullptr, 0, rep, 2))
        return false;

    erreur = rep[0];
    return true;
}
