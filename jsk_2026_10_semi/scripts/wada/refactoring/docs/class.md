```mermaid

classDiagram
    main.py <|-- null
    null <|-- node.py
    node.py <|-- arm_control.py
    node.py <|-- base_control.py
    node.py <|-- config.py
    node.py <|-- have_control.py
    node.py <|-- recognition.py

    arm_control.py <|-- __init__

    class __init__{
      +
    }

    config.py : RecogRobotConfig
    config.py : HandRobotConfig
    config.py : ArmRobotConfig
    config.py : RecogData
    config.py : BaseData

    Animal : +int age
    Animal : +String gender
    Animal: +isMammal()
    Animal: +mate()
    class Duck{
      +String beakColor
      +swim()
      +quack()
    }
    class Fish{
      -int sizeInFeet
      -canEat()
    }
    class Zebra{
        A("main.py")
        A("main.py")
        A("main.py")
        A("main.py")
      +bool is_wild
      +run()
    }
```