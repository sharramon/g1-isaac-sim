"""Annotator ownership: plug CPU annotators into render products the sensor already created."""


class SensorReaders:
    def __init__(self):
        self.annotators = {}

    def attach_annotators(self, products, annotator_names):
        """Plug the named CPU annotator into each render product, so read() can fetch its data."""
        import omni.replicator.core as rep

        for name, output in products.items():
            annotator = rep.AnnotatorRegistry.get_annotator(annotator_names[name], device="cpu")
            # Track before attaching: attach() itself can fail partway through.
            self.annotators[name] = annotator
            annotator.attach([products[name].path])

    def read(self):
        return {name: annotator.get_data() for name, annotator in self.annotators.items()}

    def close(self):
        errors = []
        for name, annotator in reversed(list(self.annotators.items())):
            try:
                annotator.detach()
                del self.annotators[name]
            except Exception as error:
                errors.append(error)
        if errors:
            raise ExceptionGroup("Could not release all sensor readers", errors)
