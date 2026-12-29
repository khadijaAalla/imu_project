# imu_project
# Driver Linux pour un capteur IMU simulé (SPI + IIO)

Auteur : Khadija Aalla ; khaoula sidi; bahija loukil

## Description
- `sim/` : contrôleur SPI virtuel, capteur IMU simulé et interruption Data Ready
- `driver/` : driver SPI + IIO (accéléromètre et gyroscope), sysfs, IRQ et workqueue

Aucun matériel réel n'est nécessaire : les mesures sont simulées.

Testé sur Ubuntu 26.04, noyau : À_COMPLÉTER

## Compilation
```bash
sudo apt install -y git build-essential linux-headers-$(uname -r)
git clone https://github.com/TON_UTILISATEUR/imu_project.git ~/imu_project
cd ~/imu_project/sim && make
cd ~/imu_project/driver && make
```

## Chargement
```bash
sudo modprobe industrialio
sudo insmod ~/imu_project/sim/imu_sim.ko
sudo insmod ~/imu_project/driver/imu_driver.ko
sudo dmesg | tail -8
cd /sys/bus/iio/devices/iio:device0
```

## Tests

### Lecture des mesures
```bash
cat in_accel_x_raw
cat in_accel_z_raw
cat in_anglvel_x_raw
cat in_accel_scale
```

### Fréquence d'échantillonnage
```bash
cat sampling_frequency                      # 100
echo 50 | sudo tee sampling_frequency
cat sampling_frequency                      # 50
echo 5000 | sudo tee sampling_frequency     # Invalid argument
```

### Seuil (valeur enregistrée dans le capteur)
```bash
cat threshold                               # 0
echo 120 | sudo tee threshold
cat threshold                               # 120
```

### Interruption et workqueue
```bash
echo 100 | sudo tee sampling_frequency
cat irq_count; sleep 1; cat irq_count
echo 50 | sudo tee sampling_frequency
cat irq_count; sleep 1; cat irq_count       # augmente environ deux fois moins vite
sleep 3; sudo dmesg | tail -8               # lignes "Data Ready #..."
```

## Déchargement
```bash
cd ~
sudo rmmod imu_driver
sudo rmmod imu_sim
```

## Travail restant
- Buffer IIO (flux continu avec `iio_readdev`)
- Device Tree
