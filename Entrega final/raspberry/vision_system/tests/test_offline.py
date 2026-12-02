"""Ejecutar desde raspberry: python -m unittest discover vision_system/tests -v"""
import csv
from datetime import datetime,timezone
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock
import cv2
import numpy as np
from vision_system.segmentation import orange_mask,marker_contours
from vision_system.features import extract_features,transform_eight
from vision_system.hardware_adapter import RoverTelemetry,HardwareAdapter
from vision_system.classifier import Classification
from vision_system.servo_adjust import calculate_servo_target
from vision_system.csv_logger import COLUMNS
from vision_system.capture import save_capture
from vision_system.manager import VisionManager
from vision_system.states import VisionState

class TestVisionOffline(unittest.TestCase):
    def _sample(self):
        img=np.zeros((480,640,3),np.uint8)
        cv2.rectangle(img,(270,190),(370,290),(0,145,255),-1)
        mask=orange_mask(img,(5,100,100),(26,255,255))
        contours=marker_contours(mask,600,.75)
        return img,contours

    def test_detection_hu_area(self):
        img,contours=self._sample()
        self.assertEqual(len(contours),1)
        f=extract_features(contours[0])
        self.assertTrue(310<f.cx<330)
        self.assertTrue(230<f.cy<250)
        self.assertEqual(len(f.hu),7)
        self.assertEqual(f.model_eight.shape,(8,))
        self.assertAlmostEqual(f.model_eight[-1],f.area_px2)
        self.assertTrue(f.area_px2>8000)

    def test_servo_correction_and_limit(self):
        result=calculate_servo_target((400.,240.),(480,640,3),(90,90),((3,0),(0,3)))
        self.assertLess(result[0],90)
        self.assertEqual(result[1],90)
        with self.assertRaises(RuntimeError):
            calculate_servo_target((400,240),(480,640,3),(90,90),None)
        with self.assertRaises(RuntimeError):
            calculate_servo_target((400,240),(480,640,3),(90,90),((0,0),(0,0)))

    def test_photo_csv(self):
        img,contours=self._sample();f=extract_features(contours[0])
        telemetry=RoverTelemetry(0,0,90,25,90.1,True,85.0,82.0,0)
        with TemporaryDirectory() as d:
            base=Path(d)
            image,row=save_capture(img,datetime.now(timezone.utc),f,Classification('cuadrado',1.2,True),telemetry,
                                   folder=base/'capturas',csv_path=base/'resultados.csv')
            self.assertTrue(image.exists())
            self.assertEqual(len(row),21)
            self.assertEqual(row['temperatura_c'],'')
            self.assertEqual(row['ldr_pct'],'')
            self.assertEqual(set(row),set(COLUMNS))
            self.assertTrue(row['imagen_path'].startswith('capturas/'))
            self.assertIn('+00:00',row['timestamp'])
            with (base/'resultados.csv').open(newline='',encoding='utf-8') as handle:
                saved=list(csv.DictReader(handle))
            self.assertEqual(len(saved),1)
            self.assertEqual(saved[0]['figura'],'cuadrado')
            self.assertNotIn('mascara_path',saved[0])
            self.assertNotIn('brazo_base_deg',saved[0])
            self.assertNotIn('error_x_px',saved[0])

    def test_extra_sensors_no_fake_values(self):
        class Interface:
            is_connected=True
            def send_opcode(self, op):
                return '[STATUS] 0,0,90,25,900,1,850,820,0'
        class Controller:
            _arduino=Interface()
        telemetry=HardwareAdapter(Controller()).read_status(require_sensors=True)
        self.assertEqual(telemetry.us1_cm,85)
        self.assertEqual(telemetry.us2_cm,82)
        self.assertIsNone(telemetry.temperature_c)
        self.assertIsNone(telemetry.ldr_pct)

    def test_legacy_csv_cannot_mix_schema(self):
        from vision_system.csv_logger import append_capture_csv
        with TemporaryDirectory() as tmp:
            p=Path(tmp)/'resultados.csv'
            p.write_text('capture_id,timestamp,figura\nCAP_1,2026-01-01,T\n',encoding='utf-8')
            with self.assertRaisesRegex(ValueError,'incompatibles'):
                append_capture_csv(p,dict.fromkeys(COLUMNS,''))

    def test_hardware_guard_blocks_simulation(self):
        class FakeInterface:
            is_connected=False
        class FakeController:
            _arduino=FakeInterface()
        hw=HardwareAdapter(FakeController())
        with self.assertRaisesRegex(RuntimeError,'no conectado'):
            hw.read_status()
        with self.assertRaisesRegex(RuntimeError,'no conectado'):
            hw.set_arm(90,90)

    def test_synthetic_source_files_available(self):
        from vision_system.training.augment_dataset import CLASSES,source_for,source_cutout,ROOT
        for label in CLASSES:
            original=source_for(ROOT/'dataset'/'fuentes',label)
            crop,mask=source_cutout(original)
            self.assertGreater(cv2.countNonZero(mask),1000)
            self.assertEqual(crop.shape[:2],mask.shape[:2])

    def test_dataset_session_identifier(self):
        from vision_system.dataset_capture import safe_name
        self.assertEqual(safe_name('Sesion02'),'sesion02')
        with self.assertRaises(ValueError): safe_name('../../escape')

    def test_mlp_input_schema(self):
        from vision_system.training.train_pose_mlp import INPUTS
        self.assertEqual(len(INPUTS),10)
        self.assertEqual(INPUTS[:7],[f'hu_{j}' for j in range(1,8)])

    def test_manager_camera_unconfigured_does_not_actuate(self):
        ctrl=Mock()
        vm=VisionManager(ctrl)
        self.assertIn('[ERROR]',vm.handle_command('AJUSTAR',('127.0.0.1',1234)))
        self.assertEqual(vm.state,VisionState.IDLE)

if __name__=='__main__':unittest.main()
