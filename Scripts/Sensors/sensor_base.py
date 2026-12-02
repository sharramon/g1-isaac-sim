from .sensor import SensorOutput
from .sensor_readers import SensorReaders
from .sensor_usd import prepare_outputs

class SensorBase:
    READERS = SensorReaders

    def __init__(self, settings):
        self.settings = settings
        self.outputs: dict[str, SensorOutput] = {}
        self.readers = self.READERS()
        self.products: dict = {}

    def validate(self, stage, robot) -> None:
        self.outputs = prepare_outputs(stage, robot, self.settings)

    def start(self, stage, robot, *, attach_readers=True) -> None:
        self.author_prims(stage)
        if attach_readers:
            self.create_products()
            # names looks like {"d435_rgb": "rgb", "d435_depth": "distance_to_image_plane"}
            names = {name: self.annotator_name(output) for name, output in self.outputs.items()}
            self.readers.attach_annotators(self.products, names)
            
    def create_products(self) -> None:
        """Turn each output's camera on. A sensor with no render product overrides this to do nothing."""
        import omni.replicator.core as rep

        for name, output in self.outputs.items():
            product = rep.create.render_product(
                output.path,
                output.settings.resolution_px,
                name="G1_" + name,
                **self.product_options(output),
            )
            self.products[name] = product

    def product_options(self, output) -> dict:
        """Extra render_product options for one output. Default: none."""
        return {}

    def annotator_name(self, output) -> str:
        """Which annotator reads this output. No default: every render sensor must answer."""
        raise NotImplementedError(f"{type(self).__name__} must implement annotator_name()")

    def author_prims(self, stage) -> None:
        """Place the sensor's prims in the stage. No default: every sensor must answer."""
        raise NotImplementedError(f"{type(self).__name__} must implement author_prims()")
    
    def read(self) -> dict:
        return self.readers.read()

    def close(self) -> None:
        """Unplug the readers first, then turn the cameras off. Keep failed handles so close() can be retried."""
        errors = []
        try:
            self.readers.close()
        except ExceptionGroup as group:
            errors.extend(group.exceptions)
        for name, product in reversed(list(self.products.items())):
            try:
                product.destroy()
                del self.products[name]
            except Exception as error:
                errors.append(error)
        if errors:
            raise ExceptionGroup("Could not release all sensor resources", errors)