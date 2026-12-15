import Sofa

class Cloud(Sofa.Prefab):
    def __init__(self, name, filename="splats/spot.ply", max_sh_degree=3):
        Sofa.Prefab.__init__(self)
        self.name = name
        self.filename = filename
        self.max_sh_degree = max_sh_degree
        self.__addSpot()

    def __addSpot(self):
        self.addObject('RequiredPlugin', name="settings", pluginName='Sofa.PointCloud')

        self.addObject("PointCloudContainer", name="container", filename=self.filename, max_sh_degree=self.max_sh_degree)
        self.container.init()


        self.addObject("PointCloudVisualModel", name="visual",
                              indices=self.container.indices.linkpath,
                              geometry=self.container.linkpath,
                              )