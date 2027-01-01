import os
import time

import numpy as np
from PIL import Image
import logging

from donkeycar.parts.datastore_v2 import Manifest, ManifestIterator


logger = logging.getLogger(__name__)


class Tub(object):
    """
    A datastore to store sensor data in a key, value format. \n
    Accepts str, int, float, image_array, image, and array data types.
    """

    def __init__(self, base_path, fields=None, metadata=[],
                 max_catalog_len=1000, read_only=False):
        """
        :param base_path:       the folder of the tub
        :param fields:          the memory key and type of each field a
                                record holds, in order, like
                                {'cam/image_array': 'image_array',
                                'user/angle': 'float'}; None for a tub that
                                exists, which knows its fields
        :param metadata:        'key:value' texts for the manifest
        :param max_catalog_len: records per catalog file
        :param read_only:       True to open the tub for reading only
        """
        fields = dict(fields or {})
        self.base_path = base_path
        self.images_base_path = os.path.join(self.base_path, Tub.images())
        self.metadata = metadata
        self.manifest = Manifest(base_path, inputs=list(fields),
                                 types=list(fields.values()),
                                 metadata=metadata, max_len=max_catalog_len,
                                 read_only=read_only)
        # the fields of the manifest if none were given
        self.input_types = fields or dict(zip(self.manifest.inputs,
                                              self.manifest.types))
        # Create images folder if necessary
        if not os.path.exists(self.images_base_path):
            os.makedirs(self.images_base_path, exist_ok=True)
        logger.info(f'Created Tub at {self.base_path}')

    def write_record(self, record=None):
        """
        Can handle various data types including images.
        """
        contents = dict()
        is_overwrite = '_index' in record
        for key, value in record.items():
            if value is None or key not in self.input_types:
                continue
            input_type = self.input_types[key]
            if input_type == 'float':
                # Handle np.float() types gracefully
                contents[key] = float(value)
            elif input_type == 'str':
                contents[key] = value
            elif input_type == 'int':
                contents[key] = int(value)
            elif input_type == 'boolean':
                contents[key] = bool(value)
            elif input_type == 'nparray':
                contents[key] = value.tolist()
            elif input_type == 'list' or input_type == 'vector':
                contents[key] = list(value)
            elif input_type == 'image_array':
                # Handle image array
                image = Image.fromarray(np.uint8(value))
                name = Tub._image_file_name(self.manifest.current_index, key)
                image_path = os.path.join(self.images_base_path, name)
                image.save(image_path)
                contents[key] = name
            elif input_type == 'gray16_array':
                # save np.uint16 as a 16bit png
                image = Image.fromarray(np.uint16(value))
                name = Tub._image_file_name(self.manifest.current_index,
                                            key, extension='.png')
                image_path = os.path.join(self.images_base_path, name)
                image.save(image_path)
                contents[key] = name

        # Private properties, allow record overwriting if '_index' is given
        if is_overwrite:
            index = record['_index']
            contents['_timestamp_ms'] = record['_timestamp_ms']
            contents['_index'] = index
            # session id is optional and not necessary in all tubs
            session_id = record.get('_session_id')
            if session_id:
                contents['_session_id'] = session_id
        else:
            index = None
            # if timestamp already given in input dict then use it, otherwise
            # create from current time
            ts = record.get('_timestamp_ms') or int(round(time.time() * 1000))
            contents['_timestamp_ms'] = ts
            contents['_index'] = self.manifest.current_index
            contents['_session_id'] = self.manifest.session_id[1]
        logger.debug(f'Writing record {contents} with index {index} ')
        self.manifest.write_record(contents, index)

    def delete_records(self, record_indexes):
        self.manifest.delete_records(record_indexes)

    def delete_last_n_records(self, n):
        # build ordered list of non-deleted indexes
        all_alive_indexes = sorted(set(range(self.manifest.current_index))
                                   - self.manifest.deleted_indexes)
        to_delete_indexes = all_alive_indexes[-n:]
        self.manifest.delete_records(to_delete_indexes)

    def restore_records(self, record_indexes):
        self.manifest.restore_records(record_indexes)

    def close(self):
        logger.info(f'Closing tub {self.base_path}')
        self.manifest.close()

    def __iter__(self):
        return ManifestIterator(self.manifest)

    def __len__(self):
        return self.manifest.__len__()

    @classmethod
    def images(cls):
        return 'images'

    @classmethod
    def _image_file_name(cls, index, key, extension='.jpg'):
        key_prefix = key.replace('/', '_')
        name = '_'.join([str(index), key_prefix]) + extension
        # Return relative paths to maintain portability
        return name


class TubWriter(object):
    """
    A Donkey part, which can write records to the datastore.
    """
    def __init__(self, base_path, fields=None, metadata=[],
                 max_catalog_len=1000, lap_timer=None):
        """
        :param base_path: the folder of the tub
        :param fields:    the memory key and type of each field, in the
                          order of the part's inputs, see Tub
        :param metadata:  'key:value' texts for the manifest
        :param max_catalog_len: records per catalog file
        :param lap_timer: a lap timer whose lap times go into the metadata
        """
        self.tub = Tub(base_path, fields, metadata, max_catalog_len)
        self.lap_timer = lap_timer
        logger.info(f'Created TubWriter for {self.tub.base_path}')

    def run(self, *args):
        assert len(self.tub.manifest.inputs) == len(args), \
            f'Expected {len(self.tub.manifest.inputs)} inputs but received' \
            f' {len(args)}'
        record = dict(zip(self.tub.manifest.inputs, args))
        logger.debug(f'Writing record: {record}')
        self.tub.write_record(record)
        return self.tub.manifest.current_index

    def __iter__(self):
        return self.tub.__iter__()

    def close(self):
        # insert lap times into metadata of tub before closing
        if self.lap_timer:
            self.tub.manifest.metadata[self.tub.manifest.session_id[1]] \
                = dict(laptimer=self.lap_timer.to_list())
        self.tub.close()

    def shutdown(self):
        logger.info(f'Shutting down TubWriter for {self.tub.base_path}')
        self.close()


class TubWiper:
    """
    Donkey part which deletes a bunch of records from the end of tub.
    This allows to remove bad data already during recording. As this gets called
    in the vehicle loop the deletion runs only once in each continuous
    activation. A new execution requires to release of the input trigger. The
    action could result in a multiple number of executions otherwise.
    """
    def __init__(self, tub, num_records=20, min_loops=4):
        """
        :param tub: tub to operate on
        :param num_records: number or records to delete
        """
        self._tub = tub
        self._num_records = num_records
        self._active_loop_count = 0  # for debouncing
        self._min_loops = min_loops
        logger.info(f'Created TubWiper for {self._tub.base_path} '
                    f'to delete {self._num_records} records')

    def run(self, is_delete):
        """
        Method in the vehicle loop. Delete records when trigger switches from
        False to True only.
        :param is_delete:   if deletion has been triggered by the caller
        :return:            true if triggered
        """
        # only run if input is true and debounced
        if is_delete:
            # increase the active loop count
            self._active_loop_count += 1
            # only trigger if we hit the counter, keeping the button pressed
            # will not trigger again, only increase the counter.
            if self._active_loop_count == self._min_loops:
                # action command
                self._tub.delete_last_n_records(self._num_records)
                # only trigger if it was released before
                logger.info(f"Wiper triggered")
                return True
        else:
            # trigger released, reset active loop count
            self._active_loop_count = 0
        return False

