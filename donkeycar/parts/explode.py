#
# part that explodes a dictionary argument into individually named arguments
#


class ExplodeDict:
    """
    part that expands a dictionary input argument
    into individually named output arguments
    """
    def __init__(self, memory, output_prefix = ""):
        """
        Break a map into key/value pairs and write
        them to the output memory, optionally
        prefixing the key on output.
        Basically, take a dictionary and write
        it to the output.
        """
        self.memory = memory
        self.prefix = output_prefix

    def run(self, key_values):
        if type(key_values) is dict:
            for key, value in key_values.items():
                self.memory[self.prefix + key] = value
        return None


class DictValues:
    """
    Gives the values of fixed keys of a dictionary input as separate
    outputs, None for a key the dictionary does not have.  Unlike
    ExplodeDict it writes through its outputs, so the keys show in the car
    loop.
    """
    def __init__(self, keys):
        """
        :param keys: the dictionary keys, in the order of the outputs
        """
        self.keys = list(keys)

    def run(self, key_values):
        values = key_values if isinstance(key_values, dict) else {}
        selected = tuple(values.get(key) for key in self.keys)
        # the vehicle stores a single output as the value itself
        return selected[0] if len(selected) == 1 else selected
