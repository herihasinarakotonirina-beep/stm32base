// =====================================================================
//  main.cpp - piles des taches corrigees + messages de diagnostic
//  A copier-coller en entier dans src/main.cpp
//  Base : ton commit "TEST securite presque fonctionnelle" (6 taches).
//  Changements marques // [PILE]
//  Aucune modification de la bibliotheque ni de platformio.ini.
//
//  Au demarrage, le moniteur serie doit afficher, dans l'ordre :
//    === Demarrage ===
//    Taches creees, RAM libre : ...
//    Scheduler lance, RAM libre : ...
//    Pile libre (mots) ...           (puis toutes les 2 s)
//  La derniere ligne affichee indique ou la carte s'arrete.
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
volatile bool panne_servo = false;
volatile bool systeme_actif = true;

// [PILE] handles des taches, pour mesurer la pile restante de chacune
TaskHandle_t h_can_rx, h_passerelle, h_can_tx, h_servo, h_moteur, h_securite;

// [PILE] Tailles des piles en MOTS (1 mot = 4 octets).
// Les taches qui calculent en float (moteur : AccelStepper, servo :
// envoie_ordre) sauvegardent aussi les registres du FPU a chaque changement
// de tache : ~200 octets de pile rien que pour ca. Avec 80 mots (320 octets),
// la tache moteur peut deborder sur la memoire de la tache servo -> plantage.
#define PILE_CAN_RX     96   // avant 64
#define PILE_PASSERELLE 140  // avant 110
#define PILE_CAN_TX     96   // inchange
#define PILE_SERVO      200  // avant 130 (float + bibliotheque Herkulex)
#define PILE_MOTEUR     160  // avant 80  (float AccelStepper) <- la plus critique
#define PILE_SECURITE   128  // avant 96  (elle affiche aussi les mesures)

void envoie_ordre(int position_deg, float vitesse);
void desactive_moteur(void);
void active_moteur(void);
void afficher_piles(void);
int ram_libre(void);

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

    delay(100);                          // [PILE] laisse le temps au moniteur
    Serial.println();
    Serial.println("=== Demarrage ===");  // [PILE]

    Mutex = xSemaphoreCreateMutex();
    Mutex_servo = xSemaphoreCreateMutex();

    Can1.begin();
    Can1.setBaudRate(1000000);

    // Files réduites au strict nécessaire pour économiser le heap
    queue_data = xQueueCreate(3, sizeof(CAN_message_t));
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

    // [PILE] on verifie que chaque tache a bien ete creee (sinon : plus de RAM)
    bool ok = true;
    ok &= (xTaskCreate(tacheCAN_RX, "CAN_RX", PILE_CAN_RX, NULL, 3, &h_can_rx) == pdPASS);
    ok &= (xTaskCreate(passerelle_CAN, "passerelle", PILE_PASSERELLE, NULL, 2, &h_passerelle) == pdPASS);
    ok &= (xTaskCreate(tacheCAN_TX, "CAN_TX", PILE_CAN_TX, NULL, 2, &h_can_tx) == pdPASS);
    ok &= (xTaskCreate(gestion_servo, "servo", PILE_SERVO, NULL, 1, &h_servo) == pdPASS);
    ok &= (xTaskCreate(gestion_moteur, "moteur", PILE_MOTEUR, NULL, 4, &h_moteur) == pdPASS);
    ok &= (xTaskCreate(tache_securite, "securite", PILE_SECURITE, NULL, 5, &h_securite) == pdPASS);

    if (!ok)
    {
        Serial.println("ERREUR : pas assez de RAM pour creer les taches");
        while (1)
            ;
    }

    // [PILE] FreeRTOS a encore besoin d'environ 2100 octets pour ses propres taches
    Serial.print("Taches creees, RAM libre : ");
    Serial.println(ram_libre());
    Serial.flush();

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
        if (Can1.read(CAN_RX_msg))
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
    uint8_t servo_id;
    int servo_degres;

    while (1)
    {
        if (xQueueReceive(queue_data, &CAN_RX_recue, portMAX_DELAY))
        {
            last_time = xTaskGetTickCount();
            if (CAN_RX_recue.id == 0x44)
            {
                if (xSemaphoreTake(Mutex_servo, pdMS_TO_TICKS(50)) == pdTRUE)
                {
                    servo_id = my_servo.getID();
                    servo_degres = (my_servo.getPosition() - 512) * 0.325;
                    xSemaphoreGive(Mutex_servo);

                    position.id = 0x100;
                    position.len = 3;
                    position.buf[0] = (uint8_t)(servo_id);
                    position.buf[1] = (uint8_t)(servo_degres);
                    position.buf[2] = (uint8_t)(servo_degres >> 8);
                    xQueueSend(q_tx_msg, &position, 0);

                    angle = (int16_t)(position.buf[1] | (position.buf[2] << 8));
                    xSemaphoreTake(Mutex, portMAX_DELAY);
                    Serial.print("Position servo : ");
                    Serial.println(angle);
                    xSemaphoreGive(Mutex);
                }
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
    HerkulexStatusError erreur;
    HerkulexStatusDetail details;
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
        }
        else
        {
            if (xQueueReceive(q_angle_msg, &ordre_servo, 0))
            {
                angle_norm = (uint16_t)(ordre_servo.buf[0] | (ordre_servo.buf[1] << 8));
                angle_cons = angle_norm - 160;

                if (xSemaphoreTake(Mutex_servo, pdMS_TO_TICKS(50)))
                {
                    envoie_ordre(angle_cons, 5);
                    xSemaphoreGive(Mutex_servo);
                }
            }

            erreur_servo.id = 0x20;
            erreur_servo.len = 1;

            uint8_t code_erreur = 0x00;
            if (xSemaphoreTake(Mutex_servo, pdMS_TO_TICKS(50)))
            {
                my_servo.getStatus(erreur, details);
                code_erreur = static_cast<uint8_t>(erreur);
                xSemaphoreGive(Mutex_servo);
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

void envoie_ordre(int position_deg, float vitesse)
{
    uint16_t position_brute;
    float temps_ms;
    uint16_t play_time;
    int pos_brute_depart = my_servo.getPosition();
    int pos_deg_depart = (pos_brute_depart - 512) * 0.325;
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
    TickType_t dernier_affichage = xTaskGetTickCount(); // [PILE]

    // [PILE] si ce message s'affiche, le scheduler a bien demarre
    xSemaphoreTake(Mutex, portMAX_DELAY);
    Serial.print("Scheduler lance, RAM libre : ");
    Serial.println(ram_libre());
    xSemaphoreGive(Mutex);

    while (1)
    {
        TickType_t now = xTaskGetTickCount();
        bool timeout_can = ((now - last_time) >= pdMS_TO_TICKS(500));

        if ((panne_servo == true || timeout_can == true) && (systeme_actif == true))
        {
            systeme_actif = false;
            desactive_moteur();
            time_disable = now;

            xSemaphoreTake(Mutex, portMAX_DELAY);
            if (panne_servo)
                Serial.println("SECURITE : desactive (panne servo)");
            if (timeout_can)
                Serial.println("SECURITE : desactive (timeout CAN)");
            xSemaphoreGive(Mutex);
        }
        else if ((systeme_actif == false) && ((now - time_disable) >= pdMS_TO_TICKS(3000)) && (timeout_can == false))
        {
            panne_servo = false;
            active_moteur();
            systeme_actif = true;

            xSemaphoreTake(Mutex, portMAX_DELAY);
            Serial.println("SECURITE : active");
            xSemaphoreGive(Mutex);
        }

        // [PILE] toutes les 2 s : pile minimale restee libre dans chaque tache
        if ((now - dernier_affichage) >= pdMS_TO_TICKS(2000))
        {
            dernier_affichage = now;
            afficher_piles();
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// [PILE] Affiche, pour chaque tache, le MINIMUM de pile reste libre depuis le
// demarrage (en mots). Si une valeur descend sous ~20, agrandir cette pile.
void afficher_piles(void)
{
    xSemaphoreTake(Mutex, portMAX_DELAY);
    Serial.print("Pile libre (mots) RX:");
    Serial.print(uxTaskGetStackHighWaterMark(h_can_rx));
    Serial.print(" pass:");
    Serial.print(uxTaskGetStackHighWaterMark(h_passerelle));
    Serial.print(" TX:");
    Serial.print(uxTaskGetStackHighWaterMark(h_can_tx));
    Serial.print(" servo:");
    Serial.print(uxTaskGetStackHighWaterMark(h_servo));
    Serial.print(" moteur:");
    Serial.print(uxTaskGetStackHighWaterMark(h_moteur));
    Serial.print(" secu:");
    Serial.println(uxTaskGetStackHighWaterMark(h_securite));
    xSemaphoreGive(Mutex);
}

// [PILE] octets encore disponibles pour le tas (xTaskCreate, xQueueCreate...),
// sans compter les 1024 octets reserves a la pile des interruptions en haut de la RAM.
extern "C" char *sbrk(int incr);
int ram_libre(void)
{
    char *fin_tas = sbrk(0);
    return (int)((&_estack - 1024) - fin_tas);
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
