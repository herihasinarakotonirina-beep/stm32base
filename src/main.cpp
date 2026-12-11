#include <Arduino.h>
#include <STM32FreeRTOS.h>
#include "STM32_CAN.h"
#include <HerkulexServo.h>
#include <AccelStepper.h>

const int PIN_STEP = PA4;
const int PIN_DIR  = PA3;
const int PIN_EN   = PB1;
const int PIN_STBY = PA5;
const int PIN_M0   = PB0; 
const int PIN_N1   = PA7;
const int PIN_N2   = PA6;

HerkulexServoBus herkulex_bus(Serial1);
HerkulexServo my_servo(herkulex_bus, 0xFD);

STM32_CAN Can1(CAN1, DEF); // PA 11 et 12

QueueHandle_t queue_data;   // file pour les trames recues
QueueHandle_t q_envoie_pos; // file pour la position 
QueueHandle_t q_tx_msg;     // file pour les trames à envoyer
QueueHandle_t q_dist_msg;   // file pour la distance moteur pas à pas
QueueHandle_t q_angle_msg;  // file pour l'angle du servo

SemaphoreHandle_t Mutex;
SemaphoreHandle_t Mutex_servo;
AccelStepper stepper(AccelStepper::DRIVER, PIN_STEP, PIN_DIR);

// Variables watchdog / sécurité (TickType_t = uint32_t pour éviter le débordement)
volatile TickType_t last_time = 0; 
volatile bool panne_servo = false;
volatile bool systeme_actif = true;

void envoie_ordre(int position_deg, float vitesse);
uint8_t lire_erreur_servo(void);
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

    queue_data  = xQueueCreate(4, sizeof(CAN_message_t));
    q_tx_msg    = xQueueCreate(4, sizeof(CAN_message_t)); 
    // q_envoie_pos = xQueueCreate(1, sizeof(CAN_message_t));
    q_dist_msg  = xQueueCreate(3, sizeof(CAN_message_t));
    q_angle_msg = xQueueCreate(3, sizeof(CAN_message_t));

    pinMode(PIN_STBY, OUTPUT);
    pinMode(PIN_EN,   OUTPUT);
    pinMode(PIN_M0,   OUTPUT);
    pinMode(PIN_N1,   OUTPUT);
    pinMode(PIN_N2,   OUTPUT);

    digitalWrite(PIN_STBY, HIGH); 
    digitalWrite(PIN_EN,   HIGH);   
    digitalWrite(PIN_M0,   LOW);    
    digitalWrite(PIN_N1,   LOW);
    digitalWrite(PIN_N2,   LOW);

    stepper.enableOutputs();

    xTaskCreate(tacheCAN_RX,    "CAN_RX",     80,  NULL, 3, NULL);
    xTaskCreate(passerelle_CAN, "passerelle", 210, NULL, 2, NULL);
    xTaskCreate(tacheCAN_TX,    "CAN_TX",     80,  NULL, 2, NULL);
    xTaskCreate(gestion_servo,  "servo",      200, NULL, 1, NULL);
    // xTaskCreate(gestion_moteur, "moteur",  128, NULL, 4, NULL);
    xTaskCreate(tache_securite, "securite",   128, NULL, 5, NULL);

    last_time = xTaskGetTickCount(); // Initialise le timer watchdog avant de démarrer
    vTaskStartScheduler();           // Lance le scheduler

    // Affiche si y'a un problème de mémoire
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
                if ((erreur & 0x10) == 0x10) Serial.println("Alerte blocage");
                if ((erreur & 0x04) == 0x04) Serial.println("Alerte surchauffe");
                if ((erreur & 0x01) == 0x01) Serial.println("Alerte tension");
                if ((erreur & 0x02) == 0x02) Serial.println("Angle max dépassé");
                if ((erreur & 0x08) == 0x08) Serial.println("packet invalide");
                if ((erreur & 0x80) == 0x80) Serial.println("Servo ne repond pas");
                xSemaphoreGive(Mutex);
            }
        }
    }
}

void tacheCAN_RX(void *pvParameters)
{
    CAN_message_t CAN_RX_msg; // message CAN pour la reception
    while (1)
    {
        if (Can1.read(CAN_RX_msg))
        {
            // Réarme le watchdog à chaque trame CAN valide reçue
            if ((CAN_RX_msg.id == 0x44) || (CAN_RX_msg.id == 0x15) || (CAN_RX_msg.id == 0x10))
            {
                last_time = xTaskGetTickCount();  
            }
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
        xQueueReceive(queue_data, &CAN_RX_recue, portMAX_DELAY);

        if (CAN_RX_recue.id == 0x44)
        {
            if (xSemaphoreTake(Mutex_servo, pdMS_TO_TICKS(50)) != pdTRUE)
                continue;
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
            Serial.printf("la position du servo est %d°\n", angle);
            xSemaphoreGive(Mutex);
        }

        if (CAN_RX_recue.id == 0x10) // ordre pour la distance du pas à pas 
        {   
            xQueueSend(q_dist_msg, &CAN_RX_recue, 0);
        }
        if (CAN_RX_recue.id == 0x15) // ordre pour l'angle consigne
        {
            xQueueSend(q_angle_msg, &CAN_RX_recue, 0);
        }
    }
}

void gestion_servo(void *pvParameters)
{
    CAN_message_t erreur_servo;
    CAN_message_t ordre_servo;
    int16_t angle_norm; // angle entre 0 et 360
    int16_t angle_cons; // normaliser entre -160 et 160

    while (1)
    {
        if (!systeme_actif)
        {
            xQueueReset(q_angle_msg);
            vTaskDelay(pdMS_TO_TICKS(50));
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

        uint8_t code_erreur = 0x00;
        if (xSemaphoreTake(Mutex_servo, pdMS_TO_TICKS(50)) == pdTRUE)
        {
            code_erreur = lire_erreur_servo();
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

// Lit le registre d'erreur du servo.
// getStatus() ne dit pas si le servo a répondu : sans réponse il renvoie de vieux octets
// (souvent != 0) -> fausse panne. Ici on renvoie 0x80 si le servo ne répond pas.
uint8_t lire_erreur_servo(void)
{
    HerkulexPacket reponse;
    if (!herkulex_bus.sendPacketAndReadResponse(reponse, 0xFD, HerkulexCommand::Stat))
        return 0x80; // servo ne répond pas (6 essais faits par la bibliothèque)
    return reponse.data[0];
}

void envoie_ordre(int position_deg, float vitesse)
{
    uint16_t position_brute;
    float temps_ms;
    uint16_t play_time;
    int pos_brute_depart = my_servo.getPosition();
    int pos_deg_depart = (pos_brute_depart - 512) * 0.325;
    int delta_pos;

    if (position_deg > 155)  position_deg = 155;
    if (position_deg < -155) position_deg = -155;

    position_brute = 512 + ((position_deg) / 0.325);
    delta_pos = abs(position_deg - pos_deg_depart);
    temps_ms = (delta_pos / vitesse) * 1000;
    play_time = temps_ms / 11.2;

    if (play_time > 255) play_time = 255;
    if (play_time < 1)   play_time = 1; 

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
            vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1));
        }
        else 
        {
             if (xQueueReceive(q_dist_msg, &CAN_distance, 0) == pdTRUE)
        {
            pas     = (uint16_t)(CAN_distance.buf[0] | (CAN_distance.buf[1] << 8));
            vitesse = (uint16_t)(CAN_distance.buf[2] | (CAN_distance.buf[3] << 8));
            stepper.setMaxSpeed(vitesse); 
            stepper.move(pas);           
        }
        stepper.run();
        }
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1)); // période fixe de 1 ms
    }
}

void tache_securite(void *pvParameters)
{
    TickType_t time_disable = 0;

    while (1)
    {
        TickType_t now = xTaskGetTickCount();
        bool timeout_can = ((now - last_time) >= pdMS_TO_TICKS(3000));

        if ((panne_servo == true || timeout_can == true) && (systeme_actif == true))
        {
            systeme_actif = false;
            desactive_moteur();
            time_disable = now;

            xSemaphoreTake(Mutex, portMAX_DELAY);
            if (panne_servo) Serial.println("SECURITE : desactive (panne servo)");
            if (timeout_can) Serial.println("SECURITE : desactive (timeout CAN)");
            xSemaphoreGive(Mutex);
        }
        // On ne réactive que si le bus CAN est revenu (timeout_can == false).
        // Avant : réactivation sans condition + last_time remis à zéro -> le timeout CAN
        // était masqué et le système faisait arrêt/marche toutes les 3 s.
        else if ((systeme_actif == false) && ((now - time_disable) >= pdMS_TO_TICKS(3000)) && (timeout_can == false))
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

// Attente du mutex : 1000 ms au lieu de 50 ms, car si le servo ne répond pas
// gestion_servo garde le mutex ~600 ms (6 essais x 100 ms) -> avant, le couple n'était pas coupé.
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
        vTaskDelay(pdMS_TO_TICKS(500)); // laisse le temps au servo de redémarrer
        my_servo.setTorqueOn();
        xSemaphoreGive(Mutex_servo);
    }
    digitalWrite(PIN_EN, HIGH);
}