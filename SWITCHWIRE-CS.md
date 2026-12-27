# Voron Switchwire · 0.18.0-beta.3

**Beta.3** přidává [náhledy H1 i H2 a volitelné porovnání profilů](docs/calibration.md#experimental-h1-fade). Pro první test ponechte původní útlum podle návodu níže. Instalace ze ZIPu v tomto návodu vynechává volitelný webový panel.

**První test za studena a pod dohledem.** Během měření se hlava opakovaně pohybuje nahoru a dolů po úhlopříčkách XZ. Beta zatím prošla simulací v Klipperu a Kalicu. Výsledek na skutečné tiskárně teprve ověřujeme.

## Pro koho je beta

* Standardní `kinematics: corexz` s jedním motorem pro každý z názvů `stepper_x`, `stepper_z` a `stepper_y`. Hybridní varianty, další motory a šroubová Z sem nepatří.
* Správně nastavený homing a rozsahy, drivery TMC přes UART nebo SPI. Na hlavě pevně uchycený tříosý akcelerometr se správně namapovanými osami X a Z.
* Doporučujeme Klipper 0.14+ nebo Kalico 2026.12+, GCC a NumPy v Pythonu Klipperu. Podrobnosti jsou v [požadavcích](docs/installation.md#requirements).

## Instalace

Zálohuj konfiguraci a případný profil. Tiskárna musí být nečinná, bez rozpracovaného nebo pozastaveného tisku. Nahraj ZIP do domovské složky na počítači tiskárny a přihlas se přes SSH jako uživatel, pod kterým běží Klipper.

**Pokud už máš plugin nainstalovaný**, poznamenej si původní adresář a v něm nejprve spusť `bash install.sh -u --no-moonraker --no-panel`. Tím uvolníš odkaz na plugin. Původní složku si nech pro návrat a během testování neprováděj aktualizace.

```sh
cd ~
unzip klipper-phase-correction-0.18.0-beta.3-switchwire.zip
cd klipper-phase-correction-0.18.0-beta.3-switchwire
bash install.sh --no-moonraker --no-panel --no-matplotlib
```

Rozbalenou složku ponech na místě. Instalátor ověří přes Moonraker, že tiskárna netiskne. Správce aktualizací ani webový panel se nemění. Pokud máš Klipper jinde než v `~/klipper`, nastav před instalací `KLIPPER_PATH`. Při chybě instalaci nepřeskakuj.

## Nejdřív jen XZ

Do printer.cfg přidej nebo uprav jedinou sekci. Místo `adxl345` uveď skutečný název čidla na hlavě, například `adxl345 head`. Cestu pro výsledky přizpůsob dané instanci tiskárny, aby měla beta vlastní složku.

```ini
[phase_correction]
steppers: stepper_x, stepper_z
accel_chip: adxl345
auto_enable: False
results_dir: ~/printer_data/config/phase_correction_switchwire
```

Restartuj **službu Klipper**. Samotný příkaz RESTART nemusí načíst nový kód. Ověř, že čidlo odpovídá. Není potřeba flashovat MCU.

1. Uvolni podložku, celou dráhu hlavy i pohyblivého portálu. Zkontroluj kabely, dok sondy a případné překážky. Nech vypnutý ohřev a měj po ruce nouzové zastavení.
2. Proveď běžný homing všech os. Spusť `PHASE_CORRECTION_CHECK`. Ověř známé fáze obou motorů a volný rozsah Z. Upozornění na pohyb po diagonálách je v pořádku. Pokud kontrola hlásí překážku měření nebo neznámou fázi, nepokračuj.
3. **Zadávej řádky postupně** a vždy vyčkej na výsledek. Po neúspěšné kalibraci nespouštěj ověření.

```gcode
PHASE_CORRECTION_CALIBRATE SPEEDS=20,40,60 ACCEL=600 TRAVEL_SPEED=40
PHASE_CORRECTION_VERIFY SPEEDS=20,40,60 ACCEL=600 TRAVEL_SPEED=40 REPEATS=3
PHASE_CORRECTION_CHECK
PHASE_CORRECTION_DISABLE
```

Hlava nejdřív přejede do výšky měření, potom do středu XY. Každý motor se změří samostatně. Úspěšná kalibrace profil uloží a **ihned zapne korekci**. Poslední příkaz ji po testu vypne. Nastavení `auto_enable: False` zabrání automatickému zapnutí po restartu.

Pro běžné ukončení použij `PHASE_CORRECTION_STOP`. Zastaví měření po aktuálním přejezdu. Při hrozící kolizi použij ihned nouzové zastavení tiskárny. Pokud přeskočí řemen, změní se poloha nebo vypadávají data, test ukonči. S neověřeným profilem netiskni.

## Limity a volitelná Y

Výchozí střed Z je uprostřed použitelného rozsahu. Rezerva od horního dorazu a od vyšší z hodnot 0 a Z minimum je alespoň 10 mm. Větší `calibration_margin` tuto rezervu zvýší. Při `max_z_velocity: 50` je strop pro samostatné měření každého motoru XZ 100 mm/s. Vyšší body se přeskočí. Limity tiskárny nezvyšuj. Krátký první test pokryje jen rychlosti do 60 mm/s.

Až po úspěšném XZ lze přidat Y s druhým čidlem na podložce. Ve stejné sekci uprav následující řádky, názvy čidel nahraď vlastními. Ostatní nastavení ponech.

```ini
steppers: stepper_x, stepper_z, stepper_y
accel_chip: adxl345 head
accel_chip_stepper_y: adxl345 bed
```

Restartuj službu, proveď homing, zkontroluj dráhu kabelu podložky a zopakuj kontrolu i studený test. Pro společný běh musí mít hlava a podložka různá čidla. Drž se základního CALIBRATE a VERIFY. Pokročilé pohybové režimy jsou pro CoreXZ v této betě vypnuté.

## Co prosím poslat zpátky

* Typ tiskárny, úpravy, verzi Klipperu nebo Kalica, drivery, mikrokroky, převody, limity Z a uchycení čidel.
* Výstup CHECK před a po měření a soubory `calibration-*.json` a `verify-*.json` ze složky výsledků. Při chybě také příkaz a příslušnou část klippy.log. Před sdílením odstraň soukromé údaje.
* Jak vypadal pohyb, jestli se změnil zvuk, zda se některé rychlosti přeskočily nebo se ztratila poloha. Teprve po vyhodnocení studeného testu má smysl porovnávat homing, sondování, první vrstvu a stejné výtisky s vypnutou a zapnutou korekcí.

## Návrat

Na nečinné tiskárně vypni korekci a v adresáři bety spusť `bash install.sh -u --no-moonraker --no-panel`. Obnov původní printer.cfg a případně původní instalaci z její složky. Při první instalaci stačí odebrat novou sekci. Restartuj službu Klipper a ověř její stav. Výsledky bety ponech oddělené. Verze 0.17.0 kalibraci dvojice XZ nepodporuje.
