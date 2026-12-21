Creation of .jar file based on source.

- open a file explorer window in folder JavaConfigurator/src
- enter CMD in the field to search for file; this will open a command window in this location
- enter the command "javac *.java" . It will create all java class in the same folder
- enter the comand "jar cfe JavaConfigurator.jar TSDZ2_Configurator *.class" . It will create the .jar file
- MOVE this .jar file one folder up (so in folder JavaConfigurator which contains other folders like experimental settings, files_to_flash, other settings and proven settings)

- you can then run the program with a double click on JavaConfigurator.jar or with the command "java -jar JavaConfigurator.jar" (when the current directory is JavaConfigurator)
- you can delete all files in src except TSDZ2_Configurator.form and TSDZ2_Configurator.java