import numpy as np
import copy
import random
import csv 

class URDFLink:
    def __init__(self, name, parent_name, recur,
                 link_length=0.1,
                 link_radius=0.1,
                 link_mass=0.1,
                 joint_type=0.1, # Note: These float values (0.1) are usually flags that get interpreted.
                 joint_parent=0.1,
                 joint_axis_xyz=0.1,
                 joint_origin_rpy_1=0.1,
                 joint_origin_rpy_2=0.1,
                 joint_origin_rpy_3=0.1,
                 joint_origin_xyz_1=0.1,
                 joint_origin_xyz_2=0.1,
                 joint_origin_xyz_3=0.1,
                 control_waveform=0.1,
                 control_amp=0.1,
                 control_freq=0.1):
        self.name = name
        self.parent_name = parent_name
        self.recur = recur
        self.link_length = link_length
        self.link_radius = link_radius
        self.link_mass = link_mass
        self.joint_type = joint_type
        self.joint_parent = joint_parent
        self.joint_axis_xyz = joint_axis_xyz
        self.joint_origin_rpy_1 = joint_origin_rpy_1
        self.joint_origin_rpy_2 = joint_origin_rpy_2
        self.joint_origin_rpy_3 = joint_origin_rpy_3
        self.joint_origin_xyz_1 = joint_origin_xyz_1
        self.joint_origin_xyz_2 = joint_origin_xyz_2
        self.joint_origin_xyz_3 = joint_origin_xyz_3
        self.control_waveform = control_waveform
        self.control_amp = control_amp
        self.control_freq = control_freq
        self.sibling_ind = 1

    def to_link_element(self, adom):
        link_tag = adom.createElement("link")
        link_tag.setAttribute("name", self.name)
        vis_tag = adom.createElement("visual")
        geom_tag = adom.createElement("geometry")
        cyl_tag = adom.createElement("cylinder")
        cyl_tag.setAttribute("length", str(self.link_length))
        cyl_tag.setAttribute("radius", str(self.link_radius))

        geom_tag.appendChild(cyl_tag)
        vis_tag.appendChild(geom_tag)

        coll_tag = adom.createElement("collision")
        c_geom_tag = adom.createElement("geometry")
        c_cyl_tag = adom.createElement("cylinder")
        c_cyl_tag.setAttribute("length", str(self.link_length))
        c_cyl_tag.setAttribute("radius", str(self.link_radius))

        c_geom_tag.appendChild(c_cyl_tag)
        coll_tag.appendChild(c_geom_tag)

        inertial_tag = adom.createElement("inertial")
        mass_tag = adom.createElement("mass")
        mass = np.pi * (self.link_radius * self.link_radius) * self.link_length # Pi * r^2 * h
        mass_tag.setAttribute("value", str(mass))
        inertia_tag = adom.createElement("inertia")
        inertia_tag.setAttribute("ixx", "0.03")
        inertia_tag.setAttribute("iyy", "0.03")
        inertia_tag.setAttribute("izz", "0.03")
        inertia_tag.setAttribute("ixy", "0")
        inertia_tag.setAttribute("ixz", "0")
        inertia_tag.setAttribute("iyx", "0")
        inertial_tag.appendChild(mass_tag)
        inertial_tag.appendChild(inertia_tag)

        link_tag.appendChild(vis_tag)
        link_tag.appendChild(coll_tag)
        link_tag.appendChild(inertial_tag)

        return link_tag

    def to_joint_element(self, adom):
        joint_tag = adom.createElement("joint")
        joint_tag.setAttribute("name", self.name + "_to_" + self.parent_name) # Assuming parent_name is already unique
        joint_tag.setAttribute("type", "revolute") # Fixed to revolute for now

        parent_tag = adom.createElement("parent")
        parent_tag.setAttribute("link", self.parent_name)
        child_tag = adom.createElement("child")
        child_tag.setAttribute("link", self.name)
        
        axis_tag = adom.createElement("axis")
        # FIX 1: Corrected joint axis logic
        if self.joint_axis_xyz <= 0.33:
            axis_tag.setAttribute("xyz", "1 0 0") # X-axis
        elif self.joint_axis_xyz <= 0.66: # Changed to elif
            axis_tag.setAttribute("xyz", "0 1 0") # Y-axis
        else: # Changed to else
            axis_tag.setAttribute("xyz", "0 0 1") # Z-axis

        limit_tag = adom.createElement("limit")
        limit_tag.setAttribute("effort", "1")
        # FIX 2: Corrected joint limits (upper > lower)
        limit_tag.setAttribute("upper", str(np.pi)) # Corrected to positive Pi
        limit_tag.setAttribute("lower", str(-np.pi)) # Corrected to negative Pi
        limit_tag.setAttribute("velocity", "1") # Default velocity limit, can be overwritten by motor freq if needed

        orig_tag = adom.createElement("origin")
        rpy1 = self.joint_origin_rpy_1 * self.sibling_ind # Apply sibling index to roll
        rpy = str(rpy1) + " " + str(self.joint_origin_rpy_2) + " " + str(self.joint_origin_rpy_3)
        orig_tag.setAttribute("rpy", rpy)
        xyz = str(self.joint_origin_xyz_1) + " " + str(self.joint_origin_xyz_2) + " " + str(self.joint_origin_xyz_3)
        orig_tag.setAttribute("xyz", xyz)

        joint_tag.appendChild(parent_tag)
        joint_tag.appendChild(child_tag)
        joint_tag.appendChild(axis_tag)
        joint_tag.appendChild(limit_tag)
        joint_tag.appendChild(orig_tag)
        return joint_tag

class Genome():
    @staticmethod
    def get_random_gene(length):
        gene = np.array([np.random.random() for i in range(length)])
        return gene

    @staticmethod
    def get_random_genome(gene_count, gene_spec=None):
        if gene_spec is None:
            gene_spec = Genome.get_gene_spec()
        
        actual_gene_length = sum(v["len"] for v in gene_spec.values())
        
        genome = [Genome.get_random_gene(actual_gene_length) for i in range(gene_count)]
        return genome

    @staticmethod
    def get_gene_spec():
        gene_spec = {
            "link-shape": {"scale":1, "len":1}, # 1 == box, 2 == cylinder
            "link-length": {"scale":2, "len":1},
            "link-radius": {"scale":1, "len":1},
            "link-recurrence": {"scale":3, "len":1}, # How many times can a gene be expressed
            "link-mass": {"scale":1, "len":1},
            "joint-type": {"scale":1, "len":1}, # 1 == revolute, 2 == continuous (interpretation in to_joint_element)
            "joint-parent":{"scale":1, "len":1}, # which parent to attach to (interpreted as index)
            "joint-axis-xyz": {"scale":1, "len":1}, # 1 == x, 2 == y, 3 == z (interpretation in to_joint_element)
            "joint-origin-rpy-1":{"scale":np.pi * 2, "len":1}, # Roll
            "joint-origin-rpy-2":{"scale":np.pi * 2, "len":1}, # Pitch
            "joint-origin-rpy-3":{"scale":np.pi * 2, "len":1}, # Yaw
            "joint-origin-xyz-1":{"scale":1, "len":1}, # X offset
            "joint-origin-xyz-2":{"scale":1, "len":1}, # Y offset
            "joint-origin-xyz-3":{"scale":1, "len":1}, # Z offset
            "control-waveform": {"scale":1, "len":1}, # 0-0.5 for Pulse, 0.5-1.0 for Sine
            "control-amp": {"scale":0.25, "len":1}, # Max amplitude for motor
            "control-freq": {"scale":1, "len":1} # Frequency for motor
        }
        total_len = 0
        for name, params in gene_spec.items():
            params["ind"] = total_len
            total_len += params["len"]
        
        return gene_spec
    
    @staticmethod
    def get_motor_only_gene_spec():
        motor_gene_spec = {
            "control-waveform": {"scale":1, "len":1},
            "control-amp": {"scale":0.25, "len":1},
            "control-freq": {"scale":1, "len":1}
        }
        total_len = 0
        for name, params in motor_gene_spec.items():
            params["ind"] = total_len
            total_len += params["len"]
        return motor_gene_spec

    @staticmethod
    def get_gene_dict(gene, spec):
        gdict = {}
        for key in spec:
            ind = spec[key]["ind"]
            scale = spec[key]["scale"]
            gdict[key] = gene[ind] * scale
        return gdict

    @staticmethod
    def get_genome_dicts(genome, spec):
        gdicts = []
        for gene in genome:
            gdicts.append(Genome.get_gene_dict(gene, spec))
        return gdicts

    @staticmethod
    def expandLinks(parent_link, uniq_parent_name, flat_links, exp_links):
        children = [l for l in flat_links if l.parent_name == parent_link.name]
        sibling_ind = 1
        for c in children:
            for r in range(int(c.recur)):
                sibling_ind = sibling_ind + 1
                c_copy = copy.copy(c)
                c_copy.parent_name = uniq_parent_name
                uniq_name = c_copy.name + str(len(exp_links))
                c_copy.name = uniq_name
                c_copy.sibling_ind = sibling_ind
                exp_links.append(c_copy)
                assert c.parent_name != c.name, "Genome::expandLinks: link joined to itself: " + c.name + " joins " + c.parent_name
                Genome.expandLinks(c, uniq_name, flat_links, exp_links)

    @staticmethod
    def genome_to_links(gdicts):
        links = []
        link_ind = 0
        parent_names = [str(link_ind)] # Start with "0" as the root link's name for parent tracking
        for gdict in gdicts:
            link_name = str(link_ind)
            # Ensure parent_ind_raw calculation is robust, and parent_names is not empty
            parent_ind_raw = gdict["joint-parent"] * len(parent_names)
            parent_ind = int(min(parent_ind_raw, len(parent_names) - 1)) # Clamp to valid index
            parent_name = parent_names[parent_ind]

            recur = gdict["link-recurrence"]
            link = URDFLink(name=link_name,
                            parent_name=parent_name,
                            recur=recur + 1, # Ensure recurrence is at least 1
                            link_length=gdict["link-length"],
                            link_radius=gdict["link-radius"],
                            link_mass=gdict["link-mass"],
                            joint_type=gdict["joint-type"],
                            joint_parent=gdict["joint-parent"],
                            joint_axis_xyz=gdict["joint-axis-xyz"],
                            joint_origin_rpy_1=gdict["joint-origin-rpy-1"],
                            joint_origin_rpy_2=gdict["joint-origin-rpy-2"],
                            joint_origin_rpy_3=gdict["joint-origin-rpy-3"],
                            joint_origin_xyz_1=gdict["joint-origin-xyz-1"],
                            joint_origin_xyz_2=gdict["joint-origin-xyz-2"],
                            joint_origin_xyz_3=gdict["joint-origin-xyz-3"],
                            control_waveform=gdict["control-waveform"],
                            control_amp=gdict["control-amp"],
                            control_freq=gdict["control-freq"])
            links.append(link)
            if link_ind != 0: # Add the current link's name to parent_names for subsequent links
                parent_names.append(link_name)
            link_ind = link_ind + 1

        if links:
            # Ensure the very first link always has parent_name="None" for URDF root
            links[0].parent_name = "None"
        return links

    @staticmethod
    def crossover(dna1, dna2):
        # Choose a random crossover point
        min_len = min(len(dna1), len(dna2))
        if min_len == 0:
            return copy.deepcopy(random.choice([dna1, dna2]))

        crossover_point = random.randint(0, min_len)

        child_dna = []
        for i in range(min_len):
            if i < crossover_point:
                child_dna.append(dna1[i])
            else:
                child_dna.append(dna2[i])

        # If one DNA is longer, append the remaining part from one parent randomly
        if len(dna1) > min_len:
            if random.random() < 0.5:
                child_dna.extend(dna1[min_len:])
        if len(dna2) > min_len:
            if random.random() < 0.5:
                child_dna.extend(dna2[min_len:])

        return child_dna

    @staticmethod
    def point_mutate(dna, rate, amount):
        new_dna = []
        for gene in dna:
            mutated_gene = np.copy(gene)
            for i in range(len(mutated_gene)):
                if random.random() < rate:
                    mutated_gene[i] += random.uniform(-amount, amount)
                    mutated_gene[i] = np.clip(mutated_gene[i], 0.0, 1.0)
            new_dna.append(mutated_gene)
        return new_dna

    @staticmethod
    def shrink_mutate(dna, rate):
        if len(dna) <= 1:
            return copy.deepcopy(dna)

        if random.random() < rate:
            dna_copy = [np.copy(gene) for gene in dna]
            remove_idx = random.randint(0, len(dna_copy) - 1)
            dna_copy.pop(remove_idx)
            return dna_copy
        else:
            return copy.deepcopy(dna)

    @staticmethod
    def grow_mutate(dna, rate, gene_spec=None):
        if random.random() < rate:
            if gene_spec is None:
                gene_spec = Genome.get_gene_spec()
            
            gene_length = sum(v["len"] for v in gene_spec.values())
            
            new_gene = Genome.get_random_gene(gene_length)
            dna_copy = [np.copy(gene) for gene in dna]
            insert_idx = random.randint(0, len(dna_copy))
            dna_copy.insert(insert_idx, new_gene)
            return dna_copy
        else:
            return copy.deepcopy(dna)

    @staticmethod
    def to_csv(dna, filename):
        with open(filename, 'w', newline='') as f:
            writer = csv.writer(f)
            for gene_arr in dna:
                writer.writerow(list(gene_arr))

    @staticmethod
    def from_csv(filename):
        dna = []
        with open(filename, 'r') as f:
            reader = csv.reader(f)
            for row in reader:
                gene_arr = np.array([float(x) for x in row if x.strip() != ''])
                if len(gene_arr) > 0:
                    dna.append(gene_arr)
        return dna