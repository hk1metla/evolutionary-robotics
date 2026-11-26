from xml.dom.minidom import getDOMImplementation
from enum import Enum
import numpy as np
import copy
import genome



class MotorType(Enum):
    NONE = 0
    PULSE = 1
    SINE = 2

class Motor:
    
    def __init__(self, waveform, amp, freq):
        
        self.waveform = waveform
        
        self.amp = amp
        
        self.freq = freq
        self.t = 0

    def get_output(self):
        
        self.t = self.t + 1 
        if self.waveform <= 0.5: 
            
            effective_freq = max(0.01, self.freq * 100) 
            return self.amp * (1 if (self.t / effective_freq) % 2 < 1 else -1)
        else: 
            effective_freq = max(0.01, self.freq * 100)
            return self.amp * np.sin(self.t / effective_freq * 2 * np.pi)


class Creature:
    def __init__(self, gene_count, fixed_morphology=False):
        self.fixed_morphology = fixed_morphology

        if self.fixed_morphology:
            self.spec = genome.Genome.get_motor_only_gene_spec()
            self.dna = genome.Genome.get_random_genome(gene_count=gene_count, gene_spec=self.spec)
            
            self.fixed_links = self._create_fixed_links_definition()
            self.fixed_joints = self._create_fixed_joints_definition()
            
            self.motor_joint_map = {
                0: "base_to_leg1",
                1: "base_to_leg2"
            }
        else:
            self.spec = genome.Genome.get_gene_spec()
            self.dna = genome.Genome.get_random_genome(gene_count=gene_count, gene_spec=self.spec)

        self.flat_links = None
        self.exp_links = None
        self.motors = []

        
        self.initial_z_position = None 
        self.max_z_achieved_raw = -float('inf') 
        
        
        self.start_position = None 
        self.last_position = None
        self.fitness_history = []

    def _create_fixed_links_definition(self):
        base_link = genome.URDFLink(name="base_link", parent_name="None", recur=1,
                                     link_length=0.5, link_radius=0.2, link_mass=0.5)
        leg1 = genome.URDFLink(name="leg1", parent_name="base_link", recur=1,
                               link_length=0.4, link_radius=0.1, link_mass=0.2)
        leg2 = genome.URDFLink(name="leg2", parent_name="base_link", recur=1,
                               link_length=0.4, link_radius=0.1, link_mass=0.2)
        return [base_link, leg1, leg2]

    def _create_fixed_joints_definition(self):
        joint1_data = {
            "name": "base_to_leg1",
            "parent_link": "base_link",
            "child_link": "leg1",
            "type": "revolute",
            "axis_xyz": "0 1 0",
            "origin_xyz": "0 -0.25 0",
            "origin_rpy": "0 0 0",
            "limit_effort": "1",
            "limit_upper": str(np.pi),
            "limit_lower": str(-np.pi),
            "limit_velocity": "1"
        }
        joint2_data = {
            "name": "base_to_leg2",
            "parent_link": "base_link",
            "child_link": "leg2",
            "type": "revolute",
            "axis_xyz": "0 1 0",
            "origin_xyz": "0 0.25 0",
            "origin_rpy": "0 0 0",
            "limit_effort": "1",
            "limit_upper": str(np.pi),
            "limit_lower": str(-np.pi),
            "limit_velocity": "1"
        }
        return [joint1_data, joint2_data]

    def get_motors(self):
        if self.motors:
            return self.motors
        self.motors = []
        if self.fixed_morphology:
            if self.dna is not None:
                for gene_arr in self.dna:
                    motor_gdict = genome.Genome.get_gene_dict(gene_arr, self.spec)
                    waveform = motor_gdict["control-waveform"]
                    amp = motor_gdict["control-amp"]
                    freq = motor_gdict["control-freq"]
                    self.motors.append(Motor(waveform, amp, freq))
        else:
            if self.exp_links is None:
                self.get_expanded_links()
            if self.exp_links:
                for link in self.exp_links:
                    if link.parent_name != "None":
                        waveform = link.control_waveform
                        amp = link.control_amp
                        freq = link.control_freq
                        self.motors.append(Motor(waveform, amp, freq))
        return self.motors

    def update_dna(self, dna):
        self.dna = dna
        self.flat_links = None
        self.exp_links = None
        self.motors = []
        self.start_position = None
        self.last_position = None
        self.initial_z_position = None
        self.max_z_achieved_raw = -float('inf')
        self.fitness_history = []

    def get_flat_links(self):
        if self.fixed_morphology:
            return self.fixed_links
        
        if self.flat_links is None:
            gdicts = genome.Genome.get_genome_dicts(self.dna, self.spec)
            self.flat_links = genome.Genome.genome_to_links(gdicts)
        return self.flat_links

    def get_expanded_links(self):
        if self.fixed_morphology:
            return self.fixed_links
        
        if self.exp_links is None:
            flat_links = self.get_flat_links()
            self.exp_links = []
            if flat_links:
                base_link = flat_links[0]
                self.exp_links.append(base_link)
                genome.Genome.expandLinks(base_link, base_link.name, flat_links, self.exp_links)
        return self.exp_links

    def to_xml(self):
        domimpl = getDOMImplementation()
        adom = domimpl.createDocument(None, "robot", None)
        robot_tag = adom.documentElement
        robot_tag.setAttribute("name", "evolved_robot")

        if self.fixed_morphology:
            links_to_build = self.fixed_links
            joints_data_to_build = self.fixed_joints
            
            for link in links_to_build:
                robot_tag.appendChild(link.to_link_element(adom))

            self.get_motors() # Ensure motors are decoded from DNA

            for i, joint_data in enumerate(joints_data_to_build):
                joint_tag = adom.createElement("joint")
                joint_tag.setAttribute("name", joint_data["name"])
                joint_tag.setAttribute("type", joint_data["type"])

                parent_tag = adom.createElement("parent")
                parent_tag.setAttribute("link", joint_data["parent_link"])
                child_tag = adom.createElement("child")
                child_tag.setAttribute("link", joint_data["child_link"])

                axis_tag = adom.createElement("axis")
                axis_tag.setAttribute("xyz", joint_data["axis_xyz"])

                limit_tag = adom.createElement("limit")
                limit_tag.setAttribute("effort", joint_data["limit_effort"])
                limit_tag.setAttribute("upper", joint_data["limit_upper"])
                limit_tag.setAttribute("lower", joint_data["limit_lower"])
                
                if i < len(self.motors):
                    limit_tag.setAttribute("velocity", str(self.motors[i].freq))
                else:
                    limit_tag.setAttribute("velocity", joint_data["limit_velocity"])

                origin_tag = adom.createElement("origin")
                origin_tag.setAttribute("rpy", joint_data["origin_rpy"])
                origin_tag.setAttribute("xyz", joint_data["origin_xyz"])

                joint_tag.appendChild(parent_tag)
                joint_tag.appendChild(child_tag)
                joint_tag.appendChild(axis_tag)
                joint_tag.appendChild(limit_tag)
                joint_tag.appendChild(origin_tag)
                
                robot_tag.appendChild(joint_tag)

        else:
            expanded_links = self.get_expanded_links()
            if expanded_links:
                robot_tag.appendChild(expanded_links[0].to_link_element(adom))
                for l in expanded_links[1:]:
                    robot_tag.appendChild(l.to_link_element(adom))
                    robot_tag.appendChild(l.to_joint_element(adom))
            else:
                print("Warning: No links generated for creature. Creating a minimal default base link.")
                minimal_link = genome.URDFLink(name="default_base", parent_name="None", recur=1, link_length=0.1, link_radius=0.1, link_mass=0.1)
                robot_tag.appendChild(minimal_link.to_link_element(adom))

        return adom.toprettyxml(indent="  ")

    def get_distance_travelled(self):
        if self.start_position is None or self.last_position is None:
            return 0
        p1 = np.asarray(self.start_position)
        p2 = np.asarray(self.last_position)
        dist = np.linalg.norm(p1[:2] - p2[:2])
        return dist

    def get_max_z_achieved(self):
        if self.initial_z_position is None:
            return 0.0
        
        
        net_gain = self.max_z_achieved_raw - self.initial_z_position
        return max(0.0, net_gain)

    def update_position(self, pos):
        if self.start_position is None:
            self.start_position = pos
            
            self.initial_z_position = pos[2] 
            
            self.max_z_achieved_raw = pos[2]
            
        else:
            self.last_position = pos
            # --- Update raw max Z achieved ---
            self.max_z_achieved_raw = max(self.max_z_achieved_raw, pos[2])
            