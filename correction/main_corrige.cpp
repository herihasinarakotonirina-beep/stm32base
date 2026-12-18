// =====================================================================
//  main.cpp corrige - a copier-coller en entier dans src/main.cpp
//  Base : ta version du commit "test securite (intense)"
//  Les changements sont marques  // [CORRECTION]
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

QueueHandle_t queue_data;  // file pour les trames recues
QueueHandle_t q_tx_msg;    // file pour les trames à envoyer
QueueHandle_t q_dist_msg;  // file pour la distance moteur pas à pas
QueueHandle_t q_angle_msg; // file pour l'angle du servo

SemaphoreHandle_t Mutex;
SemaphoreHandle_t Mutex_servo;
AccelStepper stepper(AccelStepper::DRIVER, PIN_STEP, PIN_DIR);

// Variables watchdog / sécurité
volatile TickType_t last_time = 0;
volatile TickType_t last_receive = 0;
volatile bool panne_servo = false;
volatile bool systeme_actif = true;

// [CORRECTION] derniere position lue avec succes (en degres)
volatile int16_t derniere_position = 0;

// [CORRECTION] temps max d'attente d'une reponse du servo.
// La bibliotheque attend 100 ms x 6 essais = 600 ms quand le servo ne repond
// pas, et renvoie alors l'ancienne reponse comme si de rien n'etait.
// On fait nos propres lectures : 10 ms max, et on sait si ca a marche.
#define HERKULEX_TIMEOUT_MS 10

void envoie_ordre(int position_deg, float vitesse);
bool herkulex_requete(HerkulexCommand cmd, const uint8_t *data, uint8_t len, uint8_t *rep, uint8_t rep_len);
bool lire_position_servo(int16_t &deg);
bool lire_statut_servo(uint8_t &erreur);
void desactive_moteur(void);
void active_moteur(void);

void passerelle_CAN(void *pvParameters);
void tacheCAN_TX(void *pvParameters);
void gestion_servo(void *pvParameters);
void tacheCAN_RX(void *pvParameters);
void gestion_moteur(void *pvParameters);
void tache_securite(void *pvParameters);

void setup()
{
    Serial.begin(115200);
    Serial1.setRx(PB_7);
    Serial1.setTx(PB_6);
    Serial1.begin(115200);

    Mutex = xSemaphoreCreateMutex();
    Mutex_servo = xSemaphoreCreateMutex();

    Can1.begin();
    Can1.setBaudRate(1000000);

    queue_data = xQueueCreate(8, sizeof(CAN_message_t));
    q_tx_msg = xQueueCreate(3, sizeof(CAN_message_t));
    q_dist_msg = xQueueCreate(2, sizeof(CAN_message_t));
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

    xTaskCreate(tacheCAN_RX, "CAN_RX", 64, NULL, 3, NULL);
    xTaskCreate(passerelle_CAN, "passerelle", 140, NULL, 2, NULL); // [CORRECTION] 110 -> 140
    xTaskCreate(tacheCAN_TX, "CAN_TX", 96, NULL, 2, NULL);
    xTaskCreate(gestion_servo, "servo", 160, NULL, 1, NULL);       // [CORRECTION] 130 -> 160
    xTaskCreate(gestion_moteur, "moteur", 80, NULL, 4, NULL);
    xTaskCreate(tache_securite, "securite", 96, NULL, 5, NULL);

    last_time = xTaskGetTickCount();
    vTaskStartScheduler();

    Serial.println("Insufficient RAM");
    while (1)
        ;
}

void loop()
{
}

void tacheCAN_TX(void *pvParameters)
{
    CAN_message_t msg;
    uint8_t erreur;

    while (1)
    {
        if (xQueueReceive(q_tx_msg, &msg, portMAX_DELAY))
        {
            Can1.write(msg);

            if (msg.id == 0x20)
            {
                erreur = msg.buf[0];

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
        }
    }
}

void tacheCAN_RX(void *pvParameters)
{
    CAN_message_t CAN_RX_msg;
    while (1)
    {
        // [CORRECTION] on vide toutes les trames recues, pas une seule tous les 5 ms
        while (Can1.read(CAN_RX_msg))
        {
            xQueueSend(queue_data, &CAN_RX_msg, portMAX_DELAY);
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

void passerelle_CAN(void *pvParameters)
{
    CAN_message_t CAN_RX_recue;
    CAN_message_t position;
    int16_t angle;
    int16_t lu;

    while (1)
    {
        if (xQueueReceive(queue_data, &CAN_RX_recue, portMAX_DELAY))
        {
            last_time = xTaskGetTickCount();
            if (CAN_RX_recue.id == 0x44)
            {
                // [CORRECTION] lecture rapide (10 ms max). Si le servo est occupe
                // ou ne repond pas, on renvoie la derniere position connue :
                // la reponse 0x100 part TOUJOURS.
                if (xSemaphoreTake(Mutex_servo, pdMS_TO_TICKS(20)) == pdTRUE)
                {
                    if (lire_position_servo(lu))
                        derniere_position = lu;
                    xSemaphoreGive(Mutex_servo);
                }
                angle = derniere_position;

                position.id = 0x100;
                position.len = 3;
                position.buf[0] = my_servo.getID(); // simple variable, pas d'acces au bus
                position.buf[1] = (uint8_t)(angle);
                position.buf[2] = (uint8_t)(angle >> 8);

                if (xQueueSend(q_tx_msg, &position, 0))
                {
                    last_receive = xTaskGetTickCount();
                }

                xSemaphoreTake(Mutex, portMAX_DELAY);
                Serial.print("Position servo : ");
                Serial.println(angle);
                xSemaphoreGive(Mutex);
            }

            if (CAN_RX_recue.id == 0x10)
            {
                xQueueSend(q_dist_msg, &CAN_RX_recue, 0);
            }
            if (CAN_RX_recue.id == 0x15)
            {
                xQueueSend(q_angle_msg, &CAN_RX_recue, 0);
            }
        }
    }
}

void gestion_servo(void *pvParameters)
{
    CAN_message_t erreur_servo;
    CAN_message_t ordre_servo;
    int16_t angle_norm;
    int16_t angle_cons;
    uint8_t echecs = 0; // [CORRECTION] lectures de statut ratees d'affilee
    bool ok;

    if (xSemaphoreTake(Mutex_servo, pdMS_TO_TICKS(500)) == pdTRUE)
    {
        my_servo.setTorqueOn();
        xSemaphoreGive(Mutex_servo);
    }

    while (1)
    {
        if (!systeme_actif)
        {
            xQueueReset(q_angle_msg);
            echecs = 0;
        }
        else
        {
            if (xQueueReceive(q_angle_msg, &ordre_servo, 0))
            {
                angle_norm = (uint16_t)(ordre_servo.buf[0] | (ordre_servo.buf[1] << 8));
                angle_cons = angle_norm - 160;

                if (xSemaphoreTake(Mutex_servo, pdMS_TO_TICKS(50)) == pdTRUE)
                {
                    envoie_ordre(angle_cons, 5);
                    xSemaphoreGive(Mutex_servo);
                }
            }

            erreur_servo.id = 0x20;
            erreur_servo.len = 1;

            // [CORRECTION] getStatus() de la bibliotheque renvoie l'ancienne
            // reponse quand le servo ne repond pas (=> fausses pannes).
            // Ici on sait si la lecture a marche, et il faut 3 echecs
            // d'affilee pour declarer "servo ne repond pas" (0x80).
            uint8_t code_erreur = 0x00;
            if (xSemaphoreTake(Mutex_servo, pdMS_TO_TICKS(50)) == pdTRUE)
            {
                ok = lire_statut_servo(code_erreur);
                xSemaphoreGive(Mutex_servo);

                if (ok)
                {
                    echecs = 0;
                }
                else
                {
                    code_erreur = 0x00;
                    if (++echecs >= 3)
                        code_erreur = 0x80;
                }
            }

            if (code_erreur != 0x00)
            {
                panne_servo = true;
                erreur_servo.buf[0] = code_erreur;
                xQueueSend(q_tx_msg, &erreur_servo, 0);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

// [CORRECTION] envoie une commande au servo et attend sa reponse au plus
// HERKULEX_TIMEOUT_MS. Renvoie false si pas de reponse valide.
// rep recoit les octets de donnees de la reponse (rep_len octets).
// A appeler avec Mutex_servo pris.
bool herkulex_requete(HerkulexCommand cmd, const uint8_t *data, uint8_t len, uint8_t *rep, uint8_t rep_len)
{
    uint8_t buf[20];
    uint8_t n = 0;
    const uint8_t taille = 7 + rep_len;                    // taille attendue du paquet reponse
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

            if (n == 3 && buf[2] != taille) // pas la bonne taille : on resynchronise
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
        vTaskDelay(1); // laisse tourner les autres taches pendant l'attente
    }
    return false;
}

// [CORRECTION] position calibree en degres. false si le servo n'a pas repondu.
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

// [CORRECTION] octet d'erreur du servo. false si le servo n'a pas repondu.
bool lire_statut_servo(uint8_t &erreur)
{
    // reponse STAT : statut erreur, statut detail
    uint8_t rep[2];

    if (!herkulex_requete(HerkulexCommand::Stat, nullptr, 0, rep, 2))
        return false;

    erreur = rep[0];
    return true;
}

void envoie_ordre(int position_deg, float vitesse)
{
    uint16_t position_brute;
    float temps_ms;
    uint16_t play_time;
    int16_t lu;
    int pos_deg_depart;
    int delta_pos;

    // [CORRECTION] lecture rapide ; si echec on prend la derniere position connue
    if (lire_position_servo(lu))
        derniere_position = lu;
    pos_deg_depart = derniere_position;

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

void gestion_moteur(void *pvParameters)
{
    CAN_message_t CAN_distance;
    int16_t pas;
    uint16_t vitesse;

    stepper.setAcceleration(100);
    TickType_t xLastWakeTime = xTaskGetTickCount();

    while (1)
    {
        if (!systeme_actif)
        {
            xQueueReset(q_dist_msg);
            stepper.stop();
        }
        else
        {
            if (xQueueReceive(q_dist_msg, &CAN_distance, 0) == pdTRUE)
            {
                pas = (uint16_t)(CAN_distance.buf[0] | (CAN_distance.buf[1] << 8));
                vitesse = (uint16_t)(CAN_distance.buf[2] | (CAN_distance.buf[3] << 8));
                stepper.setMaxSpeed(vitesse);
                stepper.move(pas);
            }
            stepper.run();
        }
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1));
    }
}

void tache_securite(void *pvParameters)
{
    TickType_t time_disable = 0;

    while (1)
    {
        TickType_t now = xTaskGetTickCount();
        bool timeout_can = ((now - last_time) >= pdMS_TO_TICKS(500));
        bool no_reponse_servo = ((now - last_receive) >= pdMS_TO_TICKS(500));

        if ((panne_servo == true || timeout_can == true || no_reponse_servo == true) && (systeme_actif == true))
        {
            systeme_actif = false;
            desactive_moteur();
            time_disable = now;

            xSemaphoreTake(Mutex, portMAX_DELAY);
            if (panne_servo)
                Serial.println("SECURITE : desactive (panne servo)");
            if (timeout_can)
                Serial.println("SECURITE : desactive (timeout CAN)");
            if (no_reponse_servo) // [CORRECTION] on affiche aussi cette cause
                Serial.println("SECURITE : desactive (pas de reponse position)");
            xSemaphoreGive(Mutex);
        }
        // [CORRECTION] on ne reactive que si plus aucun defaut (avant : no_reponse_servo
        // n'etait pas teste, donc reactivation puis recoupure immediate en boucle)
        else if ((systeme_actif == false) && ((now - time_disable) >= pdMS_TO_TICKS(3000)) && (timeout_can == false) && (no_reponse_servo == false))
        {
            panne_servo = false;
            active_moteur();
            systeme_actif = true;

            xSemaphoreTake(Mutex, portMAX_DELAY);
            Serial.println("SECURITE : active");
            xSemaphoreGive(Mutex);
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void desactive_moteur(void)
{
    digitalWrite(PIN_EN, LOW);
    if (xSemaphoreTake(Mutex_servo, pdMS_TO_TICKS(1000)) == pdTRUE)
    {
        my_servo.setTorqueOff();
        xSemaphoreGive(Mutex_servo);
    }
}

void active_moteur(void)
{
    if (xSemaphoreTake(Mutex_servo, pdMS_TO_TICKS(1000)) == pdTRUE)
    {
        my_servo.reboot();
        xSemaphoreGive(Mutex_servo);
    }
    vTaskDelay(pdMS_TO_TICKS(500));
    if (xSemaphoreTake(Mutex_servo, pdMS_TO_TICKS(1000)) == pdTRUE)
    {

        my_servo.setTorqueOn();
        xSemaphoreGive(Mutex_servo);
    }
    digitalWrite(PIN_EN, HIGH);
}
