# armando_vision

Pacchetto ROS 2 per avviare la camera USB di Armando tramite `usb_cam` e
riconoscere un marker ArUco con `aruco_ros`.

## Compilazione

Dalla directory principale del workspace ROS 2:

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select armando_vision
source install/setup.bash
```

I pacchetti `usb_cam`, `aruco_ros` e `camera_calibration` devono essere
installati. Su ROS 2 Humble si possono installare con:

```bash
sudo apt install ros-humble-usb-cam ros-humble-aruco-ros ros-humble-camera-calibration
```

L'immagine Docker del progetto include questi pacchetti.

## Avvio della camera

Verificare che il dispositivo sia `/dev/video2`, quindi concedere
temporaneamente l'accesso e avviare il launch:

```bash
sudo chmod 666 /dev/video2
ros2 launch armando_vision usb_camera.launch.py
```

Il nodo pubblica `/camera/image_raw` e `/camera/camera_info`. Il permesso
impostato con `chmod` viene normalmente ripristinato al riavvio.

Il dispositivo, la risoluzione e altri parametri possono essere passati al
launch, ad esempio:

```bash
ros2 launch armando_vision usb_camera.launch.py \
  video_device:=/dev/video2 image_width:=1280 image_height:=720
```

## Calibrazione intrinseca della webcam

La calibrazione va eseguita alla stessa risoluzione che verrà usata dal
riconoscitore. Per la webcam attualmente configurata usare una scacchiera con
9×6 angoli interni e quadrati da 23 mm (0.023 m), stampata al 100% e mantenuta
piana. Non usare le dimensioni esterne o il numero di quadrati al posto degli
angoli interni.

Con la camera già avviata nel container, aprire un secondo terminale:

```bash
docker exec -it armando_cnt bash
source /opt/ros/humble/setup.bash
ros2 run camera_calibration cameracalibrator \
  --size 9x6 --square 0.023 \
  --camera_name usb_camera --no-service-check \
  --ros-args -r image:=/camera/image_raw
```

`--no-service-check` evita l'attesa dei servizi stereo; il pulsante **COMMIT**
tenta di inviare la calibrazione al servizio monoculare
`/camera/set_camera_info`. Inquadrare la
scacchiera nitidamente e spostarla lentamente in posizioni, distanze e
inclinazioni diverse, coprendo centro, bordi e angoli dell'immagine. Attendere
che gli indicatori del calibratore siano completi, quindi premere **CALIBRATE**
e, dopo aver verificato il risultato, **SAVE**. Il file prodotto è
`/tmp/calibrationdata.tar.gz` nel container.

Estrarre il YAML nella cartella condivisa del pacchetto:

```bash
mkdir -p ~/ros2_ws/src/ros2_armando/armando_vision/config
tar -xzf /tmp/calibrationdata.tar.gz \
  -C ~/ros2_ws/src/ros2_armando/armando_vision/config ost.yaml
mv ~/ros2_ws/src/ros2_armando/armando_vision/config/ost.yaml \
  ~/ros2_ws/src/ros2_armando/armando_vision/config/usb_camera.yaml
```

Il pacchetto contiene `config/usb_camera.yaml` con i parametri ottenuti dalla
calibrazione corrente. Il driver USB può rifiutare il servizio **COMMIT**:
caricare il file YAML all'avvio della camera per applicare la calibrazione in
modo persistente. Fermare prima il nodo camera già avviato, poi lanciarlo con:

```bash
ros2 launch armando_vision usb_camera.launch.py \
  video_device:=/dev/video2 \
  camera_info_url:=file:///home/user/ros2_ws/src/ros2_armando/armando_vision/config/usb_camera.yaml
```

Se si avvia anche il riconoscimento ArUco, passare lo stesso `camera_info_url`
a `aruco_camera.launch.py`. Non usare il file con risoluzioni diverse da quella
usata durante la calibrazione.

La calibrazione salvata in `config/usb_camera.yaml` riporta il centro ottico
`(495.37, 104.36)` su un'immagine `640×480`. Verificare che `/camera/camera_info`
pubblichi questi valori e confrontare la stima della distanza ArUco con una
misura reale prima di usare la posa per comandare il robot.

## Riconoscimento di un marker ArUco

Per avviare camera e riconoscitore insieme:

```bash
sudo chmod 666 /dev/video2
ros2 launch armando_vision aruco_camera.launch.py \
  video_device:=/dev/video2 marker_id:=26 marker_size:=0.08
```

`marker_id` deve corrispondere all'ID stampato sul marker; `marker_size` è la
lunghezza in metri di un lato del marker. I valori predefiniti sono ID `0` e
lato `0.05` m. Per una stima corretta della posa 3D, calibrare la camera e
passare l'URL del file di calibrazione:

```bash
ros2 launch armando_vision aruco_camera.launch.py \
  marker_id:=26 marker_size:=0.08 \
  camera_info_url:=file:///percorso/assoluto/camera.yaml
```

Il nodo usa l'immagine non rettificata `/camera/image_raw` e le informazioni
camera `/camera/camera_info`. Pubblica la posa su `/aruco_single/pose`, la
trasformazione TF tra `camera_optical_frame` e `aruco_marker_frame`, e
l'immagine annotata su `/aruco_single/result`. Per visualizzare la posa:

```bash
ros2 topic echo /aruco_single/pose
```

Il launch `usb_camera.launch.py` continua ad avviare solo la camera.
