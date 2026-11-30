# VRX WAM-V Ödevi

ROS 2 Jazzy ve Gazebo Harmonic (`sydney_regatta`) üzerinde WAM-V teknesi için yaptığım kumanda sürüşü, yön PID kontrolü ve 3 hedef noktaya gitme ödevi.

## Kurulum ve Çalıştırma

Ortam: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, VRX 3.

Paketi derlemek için:

~~~bash
cd ~/vrx_ws
colcon build --merge-install --packages-select vrx_odev
source ~/vrx_ws/install/setup.bash
~~~

Çalıştırma komutları:

~~~bash
# 1. Simülasyon
ros2 launch vrx_gz competition.launch.py world:=sydney_regatta

# 2. Kumanda sürüşü (8BitDo Ultimate 2C)
ros2 launch vrx_gz usv_joy_teleop.py

# 3. Yön PID
ros2 launch vrx_odev yon_pid.launch.py

# 4. 3 hedef noktaya gitme
ros2 launch vrx_odev hedef_pid.launch.py
~~~

## Yön (Heading) PID Sonuçları

30'ar saniyelik 4 basamak (0°, +90°, -90°, 0°) testinde +90° dönüşü için çıkan sonuçlar:

| Kontrolcü | Aşım (%) | Yerleşme Süresi (±5°, s) | Kalıcı Hata (°) |
| :--- | :---: | :---: | :---: |
| P (Kp=400) | 7.0% | 5.35 | 0.06° |
| PI (Kp=400, Ki=40) | 20.6% | 10.93 | 0.84° |
| PID (Kp=400, Ki=40, Kd=500) | 16.5% | 18.32 | 1.43° |

Su tekneyi doğal olarak yavaşlattığı için sadece P bile hızlı oturdu. PI'da Ki biraz fazla gelince aşım arttı, PID'de ise Kd yüksek kaldığı için dönüş biraz yavaşladı. Üçünde de kalıcı hata 1.5° altında kaldı.

![Yön PID Grafikleri](results/yon_karsilastirma.png)

## 3 Hedef Nokta Takibi

GPS verisini başlangıç noktasına göre metreye çevirip tekneyi 3 hedefe (3 m yarıçapla) sırayla gönderdim:

| Hedef | Koordinat (x, y) | Varış Süresi (s) |
| :---: | :---: | :---: |
| 1 | (20.0, 20.0) | 14.54 s |
| 2 | (45.0, 40.0) | 32.04 s |
| 3 | (15.0, 50.0) | 51.18 s |

![Hedef Rotası](results/hedef_rota.png)

## Demo Videosu

[vrx_demo.mp4](video/vrx_demo.mp4)
