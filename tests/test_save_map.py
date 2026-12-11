"""Occupancy export must survive an unavailable pose graph."""

import importlib.util
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace as Object
from unittest import TestCase
from unittest.mock import patch

import yaml


SCRIPT = Path(__file__).resolve().parents[1] / 'scripts/save_map.py'
spec = importlib.util.spec_from_file_location('delivery_save_map', SCRIPT)
exporter = importlib.util.module_from_spec(spec)
spec.loader.exec_module(exporter)


class SaveMapTests(TestCase):
    def test_map_can_be_used_when_pose_graph_service_fails(self):
        origin = Object(position=Object(x=-2.0, y=3.0), orientation=Object(x=0, y=0, z=0, w=1))
        grid = Object(info=Object(width=3, height=2, resolution=0.05, origin=origin),
                      data=[0, 100, -1, 25, 40, 65])
        with TemporaryDirectory(prefix='Robô Industrial ') as directory:
            prefix = Path(directory) / 'galpão 01' / 'mapa'
            with patch.object(exporter, 'current_grid', return_value=grid):
                with patch.object(exporter, 'serialize_graph', side_effect=RuntimeError('indisponível')):
                    exporter.save(None, None, prefix)
            image = prefix.with_suffix('.pgm')
            self.assertEqual(image.read_bytes(), b'P5\n3 2\n255\n' + bytes([254, 205, 0, 254, 0, 205]))
            metadata = yaml.safe_load(prefix.with_suffix('.yaml').read_text(encoding='utf-8'))
            self.assertEqual(metadata['image'], image.name)
            self.assertEqual(metadata['origin'], [-2.0, 3.0, 0.0])
            self.assertFalse(prefix.with_suffix('.posegraph').exists())
            with self.assertRaisesRegex(ValueError, 'prefixo novo'):
                exporter.save(None, None, prefix)

    def test_existing_yaml_is_not_replaced_and_partial_copy_is_cleaned(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            files = [(root / f'staged.{ext}', root / f'current.{ext}') for ext in ('pgm', 'yaml')]
            for source, _ in files:
                source.write_bytes(b'new')
            existing_yaml = files[1][1]
            existing_yaml.write_bytes(b'previous')
            with self.assertRaises(FileExistsError):
                exporter.publish(files)
            self.assertEqual(existing_yaml.read_bytes(), b'previous')
            self.assertFalse(files[0][1].exists())
